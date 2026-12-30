"""Local RMUA only. Prerecorded OL1 map, fixed PWM mode. No competition use."""
from collections import deque
from contextlib import ExitStack
import threading
import json
import math
from pathlib import Path
import socket
import sys
import time

import numpy as np

from control.trajectory_reference import SampledReference
from estimation.geometry import rotation
from interfaces.contracts import Health


def route(short):
    from tools.diagnostics.pwm_migration import (GUIDES, SCENE, waypoints, plan_inputs,
                                                  WaypointCurve, CurveTiming)
    idx, points = waypoints(json.loads(SCENE.read_bytes()), stage=1)
    knots = points[:2] if short else plan_inputs(idx, points, True, GUIDES)[0]
    curve = CurveTiming(WaypointCurve(knots), 3. if short else 18.,
                        accel=.8 if short else 1.34, vertical_limit=2.95,
                        drag_per_m=0. if short else .009)
    t = np.linspace(0., curve.duration, math.ceil(curve.duration/.01)+1)
    return np.column_stack((t, *curve.sample(t)))


def checked_plan(rows, short):
    plan = SampledReference(rows)
    p, v, a = (plan.rows[:, k:k+3] for k in (1, 4, 7))
    length = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    if (np.linalg.norm(p[0]-[.506, -.027, -2.125]) > .05 or
            not ((24 < length < 26 and 10 < plan.duration < 20) if short else
                 (1484 < length < 1487 and 130 < plan.duration < 175)) or
            np.max(np.linalg.norm(v, axis=1)) > (3.01 if short else 18.) or
            np.max(abs(v[:, 2])) > 3.1 or np.max(np.linalg.norm(a, axis=1)) > 1.5):
        raise ValueError('invalid route envelope')
    dt = np.diff(plan.rows[:, 0])[:, None]
    for x, dx in ((p, v), (v, a)):
        if np.max(abs(np.diff(x, axis=0)/dt-(dx[1:]+dx[:-1])*.5)) > .01:
            raise ValueError('inconsistent route derivatives')
    return plan


def prepare(run, short):
    plan = checked_plan(route(short), short)
    with (run/'stage.npy').open('xb') as f:
        np.save(f, plan.rows)
    print('PWM reference seconds', plan.duration)


def takeoff(origin, target, elapsed):
    # NED from the measured ground position to the stationary path entrance.
    u = min(elapsed/5., 1.)
    delta = target-origin
    return (origin+delta*u**3*(10-15*u+6*u*u), delta*6*u**2*(1-u)**2,
            delta*2.4*u*(1-u)*(1-2*u))


def supervise(state, p, v, short):
    from evaluation.gate_survey.flight import flight_limit
    if state.health != Health.OK:
        raise RuntimeError('STATE_'+state.health.value)
    if flight_limit(state, high_speed=not short):
        raise RuntimeError('FLIGHT_LIMIT')
    if rotation(state.orientation_wxyz)[2, 2] < math.cos(.25):
        raise RuntimeError('TILT_LIMIT')
    error = float(np.linalg.norm(p-state.position_ned))
    if error > 1.8 or np.linalg.norm(v-state.velocity_ned) > 4.:
        raise RuntimeError('TRACKING_LIMIT')
    return error


class StereoWatch:
    """Validate stereo pairs on arrival. Image encoding and HUD capture stay off the flight loop."""

    def __init__(self):
        self.frames = {side: deque(maxlen=5) for side in ('left', 'right')}
        self.lock = threading.Lock()
        self.fault = None
        self.latest = None
        self.count = 0

    def subscribe(self, stack, rospy):
        from sensor_msgs.msg import Image
        for side in self.frames:
            sub = rospy.Subscriber('/airsim_node/drone_1/front_'+side+'/Scene', Image, self.receive,
                                   callback_args=side, queue_size=1, buff_size=2**24)
            stack.callback(sub.unregister)

    def receive(self, msg, side):
        from adapters.ros_noetic.stereo_images import decode_image
        arrival = time.monotonic()
        try:
            decode_image(msg, side, 0)
            stamp = msg.header.stamp.to_sec()
        except Exception as exc:
            self.fault = 'INVALID_STEREO: '+str(exc)
            return
        other = 'right' if side == 'left' else 'left'
        with self.lock:
            self.frames[side].append((stamp, arrival))
            for t, a in reversed(self.frames[other]):
                if abs(t-stamp) <= .005:
                    self.latest = (min(a, arrival), min(t, stamp), max(t, stamp))
                    self.count += 1
                    for q in self.frames.values():
                        q.clear()
                    break

    def fresh(self, now, stamp):
        pair = self.latest
        return (pair is not None and now-pair[0] < .4 and
                stamp-pair[1] <= .4 and pair[2]-stamp <= .05)


def fly(run, short):
    if any(name != 'lo' for _, name in socket.if_nameindex()) or not Path('/sim/Build/LinuxNoEditor/RMUA.sh').is_file():
        raise RuntimeError('isolated simulator container required')
    import rospy
    import rosgraph
    from airsim_ros.msg import RotorPWM
    from adapters.ros_noetic.control_connections import expected_control_connections
    from adapters.ros_noetic.flight_sensors import FlightSensors
    from control.control_authority.lease import ControlLease, check_graph
    from control.control_authority.graph_monitor import GraphMonitor
    from control.pwm_publisher.guard import PwmCommand, CommandGuard
    from control.motor_allocator.allocator import MotorAllocator
    from control.se3_controller.controller import Se3Controller

    plan = checked_plan(np.load(run/'stage.npy', allow_pickle=False), short)
    cfg = json.loads(Path('configs/vehicle_identification.json').read_text())
    allocator, controller = MotorAllocator(cfg), Se3Controller(cfg)
    rospy.init_node('local_ol1_pwm', anonymous=True, disable_signals=True)
    node = rospy.get_name()
    master = rosgraph.Master(node)
    topic = '/airsim_node/drone_1/rotor_pwm_cmd'
    allowed = set(json.loads(Path('configs/official_baseline.yaml').read_text())['sensors'])

    def audit(active):
        graph = master.getSystemState()
        pubs, subs, _ = graph
        check_graph(dict(pubs), node, 'PWM', active)
        inputs = {t for t, nodes in subs if node in nodes}
        if not inputs or inputs-allowed:
            raise RuntimeError('INPUT_WHITELIST_POLICY')
        if active and expected_control_connections(graph, topic)[0] != 1:
            raise RuntimeError('PWM_BACKEND')
        return sorted(inputs)

    info = dict(mode='PWM', prerecorded=True, short=short, official_result='UNKNOWN',
                route_s=plan.duration, fault=None, reached_reference_end=False)
    with ExitStack() as stack:
        stack.enter_context(ControlLease(rospy.get_param('/run_id'), 'PWM'))
        sensors = FlightSensors(track_startup_velocity=True, allow_stationary_bootstrap=True)
        stack.callback(sensors.close)
        capture = StereoWatch()
        capture.subscribe(stack, rospy)
        deadline = time.monotonic()+10
        while time.monotonic() < deadline:
            time.sleep(.02)
            if capture.fault:
                raise RuntimeError(capture.fault)
            if capture.count < 20:
                continue
            try:
                state, raw = sensors.read()
            except RuntimeError as exc:
                if str(exc) in ('STALE_IMU', 'NO_INITIAL_STATE'):
                    continue
                raise
            if state.health == Health.OK and capture.fresh(time.monotonic(), state.metadata.stamp):
                bootstrap = sensors.bootstrap_at_rest_before_control()
                if bootstrap is not None:
                    break
        else:
            raise RuntimeError('NO_HEALTHY_START')
        info['bootstrap'] = bootstrap
        origin = np.array(bootstrap['position'])
        if np.linalg.norm(origin-[0., 0., .32]) > .5:
            raise RuntimeError('UNEXPECTED_START')
        audit(False)
        sensors.seal_precontrol()
        pub = rospy.Publisher(topic, RotorPWM, queue_size=1)
        stack.callback(pub.unregister)
        deadline = time.monotonic()+2
        while not pub.get_num_connections() and time.monotonic() < deadline:
            time.sleep(.01)
        info['topics'] = audit(True)
        monitor = GraphMonitor(lambda: audit(True))
        stack.callback(monitor.close)
        monitor.start()
        log = stack.enter_context((run/'trajectory.jsonl').open('x', buffering=1))
        sensors.arm_rate_guard()
        sensors.seal_startup_velocity()
        initial, _ = sensors.read()
        guard = CommandGuard(initial.metadata.epoch, minimum_period=.0105)
        epoch = initial.metadata.stamp
        last = epoch-.02
        start = time.monotonic()
        sent = 0
        route_start = None
        try:
            while not rospy.is_shutdown():
                now = time.monotonic()
                if now-start > (35 if short else 200):
                    raise RuntimeError('DURATION_LIMIT')
                state, raw = sensors.read()
                stamp = state.metadata.stamp
                elapsed = stamp-epoch
                monitor.check()
                if pub.get_num_connections() != 1:
                    raise RuntimeError('PWM_SUBSCRIBER_COUNT')
                if capture.fault or not capture.fresh(now, stamp):
                    info['stereo_fault'] = dict(now=now, stamp=stamp, pair=capture.latest)
                    raise RuntimeError(capture.fault or 'STALE_STEREO')
                if guard.last_wall is not None and now-guard.last_wall > .1:
                    raise RuntimeError('CONTROL_DEADLINE')
                dt = stamp-last
                if dt > .05:
                    info['state_gap_s'] = dt
                    raise RuntimeError('CONTROL_STATE_GAP')
                if dt < .018:
                    time.sleep(.001)
                    continue
                last = stamp
                if route_start is None:
                    p, v, a = takeoff(origin, plan.rows[0, 1:4], elapsed)
                    if elapsed > 8:
                        raise RuntimeError('TAKEOFF_TIMEOUT')
                    if (elapsed >= 5.5 and np.linalg.norm(p-state.position_ned) < .35
                            and np.linalg.norm(state.velocity_ned) < .4):
                        route_start = elapsed
                        info['takeoff_s'] = elapsed
                t = 0. if route_start is None else elapsed-route_start
                if route_start is not None:
                    p, v, a = plan.sample(t)
                error = supervise(state, p, v, short or route_start is None)
                feedforward = a.copy()
                if not short:
                    feedforward[:2] += .0085*v[:2]*abs(v[:2])
                wrench = controller.step(state, p, v, feedforward, dt=dt)
                allocation = allocator.allocate(wrench.thrust, wrench.moment)
                if allocation.saturated:
                    raise RuntimeError('PWM_SATURATION')
                cmd = PwmCommand(stamp, state.metadata.epoch, sent, allocation.pwm)
                arrival = raw['imu_callback_arrival_wall_monotonic']
                with sensors.lock:
                    if sensors.fault:
                        raise RuntimeError(sensors.fault)
                    accepted = guard.accept(cmd, sensors.clock, time.monotonic(), arrival)
                    if accepted:
                        msg = RotorPWM()
                        msg.header.seq = sent
                        msg.header.stamp = rospy.Time.from_sec(stamp)
                        msg.rotorPWM0, msg.rotorPWM1, msg.rotorPWM2, msg.rotorPWM3 = cmd.values
                        guard.before_publish(cmd, sensors.clock, time.monotonic(), arrival)
                if accepted:
                    pub.publish(msg)
                    guard.published(time.monotonic())
                    sent += 1
                    print(json.dumps(dict(t=elapsed, route=t, stamp=stamp, host=arrival, published=guard.last_wall,
                                          ned=state.position_ned, velocity=state.velocity_ned,
                                          wxyz=state.orientation_wxyz, omega=state.angular_velocity_body,
                                          reference=p.tolist(), v=v.tolist(), a=a.tolist(), error_m=error,
                                          pwm=cmd.values, accel=wrench.acceleration_reference)), file=log)
                    if t >= plan.duration+2. and error < .35 and np.linalg.norm(state.velocity_ned) < .4:
                        info['reached_reference_end'] = True
                        break
                if time.monotonic()-now > .1:
                    raise RuntimeError('CONTROL_DEADLINE')
                time.sleep(.006)
            if not info['reached_reference_end']:
                raise RuntimeError('INCOMPLETE')
        except Exception as exc:
            info['fault'] = str(exc)
            raise
        finally:
            info.update(commands=sent, wall_s=time.monotonic()-start, last_ned=state.position_ned,
                        last_velocity=state.velocity_ned, rate_event=sensors.rate_guard_event,
                        graph=monitor.summary(), frames=capture.count)
            (run/'summary.json').write_text(json.dumps(info, indent=2)+'\n')


if __name__ == '__main__':
    action, folder, mode = sys.argv[1:]
    if mode not in ('pwm-gate', 'pwm-stage'):
        raise ValueError('unknown route')
    {'prepare': prepare, 'fly': fly}[action](Path(folder), mode == 'pwm-gate')
