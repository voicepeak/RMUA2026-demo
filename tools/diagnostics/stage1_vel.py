"""Local OL1 stage 1 VEL diagnostic with prerecorded map. Never competition input."""
from contextlib import ExitStack
import json
import math
from pathlib import Path
import socket
import sys
import time

import numpy as np


def prepare(run):
    from tools.diagnostics.follow_ol1 import ROOT, SCENE, WaypointCurve, CurveTiming, plan_inputs, waypoints
    guides = ROOT/'docs/evidence/ol1_speed_20261230/auto_guides.json'
    indices, points = waypoints(json.loads(SCENE.read_bytes()), stage=1)
    knots, _ = plan_inputs(indices, points, True, guides)
    curve = CurveTiming(WaypointCurve(knots), 20., accel=1.15)
    p, v, _ = curve.sample(np.r_[np.arange(0., curve.duration, .01), curve.duration])
    # Keep the spatial path. Give vertical tracking and braking spare authority.
    speed = np.linalg.norm(v, axis=1)
    direction = v/np.maximum(speed[:, None], 1e-9)
    cap = np.minimum(speed, 2.9/np.maximum(abs(direction[:, 2]), 1e-8))
    ds = np.linalg.norm(np.diff(p, axis=0), axis=1)
    station = np.r_[0., np.cumsum(ds)]
    slope = 2*1.12*station
    v2 = np.minimum.accumulate(cap**2-slope)+slope
    v2 = np.minimum.accumulate((v2+slope)[::-1])[::-1]-slope
    ref = np.column_stack((p, direction*np.sqrt(np.maximum(v2, 0.))[:, None], station))
    np.save(run/'reference.npy', ref)
    print('planned length, duration', station[-1], np.sum(ds/np.maximum(np.sqrt(np.maximum(v2[:-1], 0.)), .1)))


def command(ref, index, state):
    from estimation.geometry import rotation
    p = np.array(state.position_ned)
    left, right = max(0, index-50), min(len(ref), index+200)
    d = ref[left:right, :3]-p
    i = left+int(np.argmin(np.einsum('ij,ij->i', d, d)))
    error = float(np.linalg.norm(ref[i,:3]-p))
    if error > 3.5:
        raise RuntimeError('ROUTE_DEVIATION')
    # Small spatial lookahead to get moving even from rest.
    j = min(len(ref)-1, i+14)
    velocity = ref[j,3:6]+1.2*(ref[i,:3]-p)
    if i < 150:
        velocity[0] = max(velocity[0], .8)
    attitude = rotation(state.orientation_wxyz)
    yaw = math.atan2(attitude[1,0], attitude[0,0])
    c, s = math.cos(yaw), math.sin(yaw)
    x, y, z = velocity
    scale = max(1., math.hypot(x,y)/18.)
    return i, error, ((c*x+s*y)/scale, (-s*x+c*y)/scale, float(np.clip(-z,-3.25,3.25)), 0.)


def fly(run):
    if any(name != 'lo' for _, name in socket.if_nameindex()) or not Path('/sim/Build/LinuxNoEditor/RMUA.sh').is_file():
        raise RuntimeError('isolated simulator container required')
    import rosgraph
    import rospy
    from adapters.ros_noetic.flight_sensors import FlightSensors
    from control.control_authority.lease import check_graph
    from control.pwm_publisher.guard import CommandGuard
    from evaluation.gate_survey.capture import Capture, window_id
    from evaluation.gate_survey.flight import DirectVelocityCommand, flight_limit, send
    from interfaces.contracts import Health
    from rl_policy.runtime.vel_output import VelOutput
    ref = np.load(run/'reference.npy', allow_pickle=False)
    rospy.init_node('stage1_map_diagnostic', anonymous=True, disable_signals=True)
    node = rospy.get_name()
    master = rosgraph.Master(node)
    allowed = set(json.loads(Path('configs/official_baseline.yaml').read_text())['sensors'])

    def audit(require_self):
        pubs, subs, _ = master.getSystemState()
        check_graph(dict(pubs), node, 'VEL', require_self)
        topics = {t for t, nodes in subs if node in nodes}
        if not topics or topics-allowed:
            raise RuntimeError('INPUT_WHITELIST_POLICY')
        return sorted(topics)

    summary = dict(mode='local_vel_map_diagnostic', official_result='UNKNOWN')
    i = sent = 0
    with ExitStack() as stack:
        sensors = FlightSensors()
        stack.callback(sensors.close)
        capture = Capture(run, window_id())
        capture.subscribe(stack, rospy)
        deadline = time.monotonic()+25
        while time.monotonic() < deadline:
            time.sleep(.025)
            if capture.fault:
                raise RuntimeError(capture.fault)
            try:
                state, _ = sensors.read()
            except RuntimeError as exc:
                if str(exc) not in ('STALE_IMU', 'NO_INITIAL_STATE'):
                    raise
                continue
            if state.health == Health.OK and min(capture.count.values()) >= 2:
                break
        else:
            raise RuntimeError('NO_HEALTHY_START')
        summary['topics'] = audit(False)
        sensors.seal_precontrol()
        output = VelOutput.open(stack, rospy, audit)
        guard = CommandGuard(state.metadata.epoch, minimum_period=.012)
        log = stack.enter_context((run/'trajectory.jsonl').open('x', buffering=1))
        start = time.monotonic()
        airborne = False
        stopping = 0
        try:
            while not rospy.is_shutdown():
                tick = time.monotonic()
                state, raw = sensors.read()
                if state.health != Health.OK:
                    raise RuntimeError('STATE_'+state.health.value)
                event = flight_limit(state, high_speed=True)
                if event:
                    summary['limit_event'] = event
                    raise RuntimeError('FLIGHT_LIMIT')
                if capture.fault:
                    raise RuntimeError(capture.fault)
                if tick-start >= 200.:
                    raise RuntimeError('DURATION_LIMIT')
                if not airborne:
                    diff = state.position_ned[2]-ref[0,2]
                    airborne = abs(diff)<.2 and abs(state.velocity_ned[2])<.45
                    values = (0.,0.,float(np.clip(diff,-.7,.9)),0.)
                    error = None
                if airborne:
                    i, error, values = command(ref, i, state)
                    if ref[-1,6]-ref[i,6] < .5 and np.linalg.norm(state.velocity_ned) < .4:
                        stopping += 1
                        values = (0.,)*4
                if not capture.fresh(tick, state.metadata.stamp):
                    values = (0.,)*4
                if send(output, sensors, guard, sent, state, raw, values, command_type=DirectVelocityCommand):
                    sent += 1
                    print(json.dumps(dict(epoch=state.metadata.epoch,health=state.health.value,host=raw['imu_callback_arrival_wall_monotonic'],stamp=state.metadata.stamp,
                              ned=state.position_ned,velocity=state.velocity_ned,wxyz=state.orientation_wxyz,
                              vel_cmd=values,station=ref[i,6],error_m=error,publish_host=guard.last_wall)), file=log)
                    if stopping >= 20:
                        summary['reached_reference_end'] = True
                        break
                time.sleep(max(.001,.025-(time.monotonic()-tick)))
        except Exception as exc:
            summary['fault'] = str(exc)
            raise
        finally:
            summary.update(commands=sent, elapsed=time.monotonic()-start, station_m=ref[i,6],frames=capture.count,
                           last_ned=state.position_ned, last_velocity=state.velocity_ned)
            (run/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')


if __name__ == '__main__':
    {'prepare':prepare, 'fly':fly}[sys.argv[1]](Path(sys.argv[2]))
