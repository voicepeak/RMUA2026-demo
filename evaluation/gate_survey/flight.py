"""Dedicated local simulator VEL scene, independent of PWM and model_3300."""
from contextlib import ExitStack
import json
import math
from pathlib import Path
import threading
import time
from urllib.parse import urlparse

from adapters.ros_noetic.flight_sensors import FlightSensors
from control.pwm_publisher.guard import CommandGuard
from control.vel_benchmark.controller import VelocityCommand
from estimation.geometry import rotation
from interfaces.contracts import Health
from rl_policy.runtime.vel_output import VelOutput

ZERO = (0., 0., 0., 0.)
HIGH_SPEED_HORIZONTAL = 20.
HIGH_SPEED_OVERSPEED = 22.
BASE_OVERSPEED = 4.


class HighSpeedVelocityCommand(VelocityCommand):
    vertical_limit = 1.

    def _translation_allowed(self):
        x, y, z = self.values[:3]
        return math.hypot(x, y) <= HIGH_SPEED_HORIZONTAL + 1e-9 and abs(z) <= self.vertical_limit


class DirectVelocityCommand(HighSpeedVelocityCommand):
    vertical_limit = HIGH_SPEED_HORIZONTAL


def motion(keys, *, high_speed=False, vertical_speed=1.):
    def axis(positive, negative):
        return int(positive in keys) - int(negative in keys)
    xyz = axis('w', 's'), axis('d', 'a'), axis('space', 'c')
    fine = bool(keys.intersection(('shift_l', 'shift_r')))
    yaw = 20.*axis('e', 'q')
    if high_speed and not fine:
        scale = HIGH_SPEED_HORIZONTAL / max(1., math.hypot(*xyz[:2]))
        return xyz[0] * scale, xyz[1] * scale, xyz[2] * vertical_speed, yaw
    speed = .25 if fine else 1.
    scale = speed / max(1., math.hypot(*xyz))
    return tuple(v * scale for v in xyz) + (yaw,)


def overspeed(velocity, *, high_speed=False):
    if high_speed:
        return math.hypot(*velocity[:2]) > HIGH_SPEED_OVERSPEED or abs(velocity[2]) > BASE_OVERSPEED
    return math.hypot(*velocity) > BASE_OVERSPEED


def flight_limit(state, *, high_speed=False):
    tilt_cosine = float(rotation(state.orientation_wxyz)[2, 2])
    angular_speed = math.hypot(*state.angular_velocity_body)
    exceeded = []
    if tilt_cosine < math.cos(.35):
        exceeded.append('tilt')
    if overspeed(state.velocity_ned, high_speed=high_speed):
        exceeded.append('speed')
    if angular_speed > 1.:
        exceeded.append('angular_speed')
    if not exceeded:
        return None
    return dict(exceeded=exceeded, stamp=state.metadata.stamp,
                tilt_degrees=math.degrees(math.acos(max(-1., min(1., tilt_cosine)))),
                horizontal_speed_m_s=math.hypot(*state.velocity_ned[:2]),
                vertical_speed_m_s=float(state.velocity_ned[2]),
                angular_speed_rad_s=angular_speed)


def send(out, sensors, guard, seq, state, raw, values, *, command_type=VelocityCommand, stop=False):
    meta = state.metadata
    cmd = command_type(meta.stamp, meta.epoch, seq, values)
    arrival = raw['imu_callback_arrival_wall_monotonic']
    out.check()
    if out.publisher.get_num_connections() != 1:
        raise RuntimeError('VEL_SUBSCRIBER_COUNT')
    with sensors.lock:
        if sensors.fault:
            raise RuntimeError(sensors.fault)
        if not guard.accept(cmd, sensors.clock, time.monotonic(), arrival):
            return False
        guard.before_publish(cmd, sensors.clock, time.monotonic(), arrival)
    out.publish(meta, seq, values, stop=stop)
    guard.published(time.monotonic())
    return True


class Flight:
    def __init__(self, capture):
        self.capture = capture
        self.intent = (0., ZERO)
        self.arm = threading.Event()
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.state = None
        self.ready = self.active = False
        self.error = None
        self.reason = 'operator_exit'
        self.sent = 0

    def _work(self):
        try:
            with ExitStack() as stack:
                self._run(stack)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
        finally:
            self.active = False
            self.stop.set()

    def _run(self, stack):
        import rosgraph
        import rospy
        from control.control_authority.lease import check_graph

        if urlparse(rosgraph.get_master_uri()).hostname not in ('localhost', '127.0.0.1', '::1'):
            raise RuntimeError('Use a local simulator ROS master only')
        rospy.init_node('rmua_gate_survey', anonymous=True, disable_signals=True)
        node = rospy.get_name()
        master = rosgraph.Master(node)
        sensors = FlightSensors()
        stack.callback(sensors.close)
        self.capture.subscribe(stack, rospy)
        config = Path(__file__).resolve().parents[2]/'configs/official_baseline.yaml'
        allowed = set(json.loads(config.read_text())['sensors'])

        def audit(require_self):
            pubs, subs, _ = master.getSystemState()
            check_graph(dict(pubs), node, 'VEL', require_self)
            inputs = {topic for topic, nodes in subs if node in nodes}
            if not inputs or inputs - allowed:
                raise RuntimeError('INPUT_WHITELIST_POLICY')

        deadline = time.monotonic() + 25.
        while not self.stop.wait(.025):
            if self.capture.fault:
                raise RuntimeError(self.capture.fault)
            if time.monotonic() > deadline:
                raise RuntimeError('Not armed within 25 s. Check IMU/GPS, stereo, HUD and Enter.')
            try:
                state, _ = sensors.read()
            except RuntimeError as exc:
                if str(exc) not in ('STALE_IMU', 'NO_INITIAL_STATE'):
                    raise
                continue
            self.state = state
            if state.health == Health.OK and min(self.capture.count.values()) >= 2:
                self.ready = True
                if self.arm.is_set():
                    break
        else:
            return

        audit(False)
        sensors.seal_precontrol()
        stream = stack.enter_context((self.capture.run/'trajectory.jsonl').open('x', buffering=1))
        out = VelOutput.open(stack, rospy, audit)
        guard = CommandGuard(state.metadata.epoch, minimum_period=.012)
        deadline = time.monotonic() + 200.
        self.active = True
        neutral = 0
        while not rospy.is_shutdown():
            tick = time.monotonic()
            if tick >= deadline:
                self.reason = 'duration_limit'
                self.stop.set()
            state, raw = sensors.read()
            self.state = state
            if state.health != Health.OK:
                raise RuntimeError('STATE_' + state.health.value)
            if (rotation(state.orientation_wxyz)[2, 2] < math.cos(.35)
                    or math.hypot(*state.velocity_ned) > 4.
                    or math.hypot(*state.angular_velocity_body) > 1.):
                raise RuntimeError('FLIGHT_LIMIT')
            heartbeat, values = self.intent
            if self.capture.fault:
                self.error = self.capture.fault
                self.stop.set()
            if (self.stop.is_set() or tick-heartbeat > .15 or
                    not self.capture.fresh(tick, state.metadata.stamp)):
                values = ZERO
            if send(out, sensors, guard, self.sent, state, raw, values):
                self.sent += 1
                meta = state.metadata
                print(json.dumps(dict(host=raw['imu_callback_arrival_wall_monotonic'],
                                      stamp=meta.stamp, epoch=meta.epoch, health=state.health.value,
                                      ned=state.position_ned, velocity=state.velocity_ned,
                                      wxyz=state.orientation_wxyz, vel_cmd=values,
                                      publish_host=guard.last_wall)), file=stream)
                if self.stop.is_set() and values == ZERO:
                    neutral += 1
                    if neutral >= 3:
                        return
            time.sleep(max(.001, .025 - (time.monotonic() - tick)))
        raise RuntimeError('ROS shutdown')
