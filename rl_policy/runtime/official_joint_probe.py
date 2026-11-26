"""Run or observe the joint PPO actor in the official UE4 simulator."""
import argparse
from collections import Counter
from contextlib import ExitStack
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from adapters.ros_noetic.flight_sensors import FlightSensors
from estimation.geometry import rotation
from estimation.history import PoseHistory
from rl_policy.runtime.centerline import Centerline, CenterlineCourse
from rl_policy.runtime.evidence import RunEvidence, run_provenance
from rl_policy.runtime.gate_route import ObservedGateRoute
from rl_policy.runtime.joint_observations import JointActor, JointObservations, actor_observations
from rl_policy.runtime.vel_output import VEL_ACCELERATION, VelOutput


POLICY_PERIOD_S = .1  # model_3300 checkpoint recipe: environment.env.control_dt


def beta_takeoff_velocity(z, target_z, previous_vz, dt):
    """Apply beta's vertical RECON climb until the policy takes control."""
    if not all(math.isfinite(v) for v in (z, target_z, previous_vz, dt)) or not 0 <= dt <= .2:
        raise ValueError("invalid beta takeoff input")
    requested = min(.6, max(.4, 2. * (z - target_z)))
    minimum = max(0., previous_vz - 6. * dt)
    maximum = min(.6, previous_vz + 6. * dt)
    return 0., 0., float(np.clip(requested, minimum, maximum)), 0.


def run(args, centerline):
    count = dict(actions=0, commands=0, native_commands=0, missing_gate=0,
                 missing_lidar=0, missing_imu=0, skipped_publications=0)
    state_health = Counter()
    fault = None
    initial_topics = []
    climb_ended_at = handoff_at = None
    target_z = -1.8 if args.continuous else None
    gate_track = None
    last_state = None
    inputs = output = None
    provenance = {}
    evidence = RunEvidence(args.run_dir)
    stack = ExitStack()
    try:
        evidence.start(stack)
        provenance = run_provenance(args.model, args.centerline)

        import rosgraph
        import rospy
        from control.control_authority.lease import check_graph

        actor = JointActor(args.model)
        rospy.init_node("rmua_joint_ppo_probe", anonymous=True, disable_signals=True)
        node = rospy.get_name()
        master = rosgraph.Master(node)
        sensors = FlightSensors(pose_history=PoseHistory())
        stack.callback(sensors.close)
        inputs = JointObservations(sensors)
        stack.callback(inputs.close)
        config = Path(__file__).resolve().parents[2] / "configs/official_baseline.yaml"
        allowed = set(json.loads(config.read_text())["sensors"])

        def check(require_self):
            pubs, subs, _ = master.getSystemState()
            check_graph(dict(pubs), node, "VEL", require_self)
            topics = sorted(topic for topic, nodes in subs if node in nodes)
            if not topics or set(topics) - allowed:
                raise RuntimeError("INPUT_WHITELIST_POLICY")
            return topics

        startup_deadline = time.monotonic() + 24
        initial_topics = check(False)
        while time.monotonic() < startup_deadline:
            try:
                state, _ = sensors.read()
            except RuntimeError:
                time.sleep(.02)
                continue
            _, depth = inputs.read(state)
            if depth is not None:
                break
            time.sleep(.02)
        else:
            raise RuntimeError("NO_SYNCED_LIDAR_STATE")

        start_stamp = state.metadata.stamp
        if args.continuous:
            previous_vz, previous_stamp = 0., None
            evidence.start_commands(stack)
            output = VelOutput.open(stack, rospy, check)
            sensors.seal_precontrol()

        next_actor_stamp = None
        deadline = time.monotonic() + args.duration if args.duration is not None else math.inf
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            tick = time.monotonic()
            try:
                state, _ = sensors.read()
                gates, depth = inputs.read(state)
                state, _ = sensors.read()
            except RuntimeError as error:
                if str(error) != "STALE_IMU":
                    raise
                count["missing_imu"] += 1
                time.sleep(.02)
                continue
            if gate_track is None:
                position = np.asarray(state.position_ned)
                ahead = (item for item in gates if (item.center - position) @ item.normal > 0.)
                first = min(ahead, key=lambda item: np.linalg.norm(item.center - position), default=None)
                if first is not None:
                    gate_track = ObservedGateRoute(first)
            if gate_track is not None:
                gate_track.observe(gates, state.position_ned)
            gate = None if args.zero_gates or gate_track is None else gate_track.target
            if depth is not None:
                depth = inputs.current_depth(state)
            route_offset, route_direction, station = centerline.project(state.position_ned)
            route_heading = math.atan2(route_direction[1], route_direction[0])
            attitude = rotation(state.orientation_wxyz)
            yaw = math.atan2(attitude[1, 0], attitude[0, 0])
            yaw_error = (route_heading - yaw + math.pi) % (2 * math.pi) - math.pi
            yaw_rate = math.degrees(yaw_error)
            last_state = state
            state_health[state.health.value] += 1
            stamp = state.metadata.stamp
            elapsed = stamp - start_stamp
            phase = "actor"
            if output is not None and handoff_at is None:
                altitude_error = state.position_ned[2] - target_z
                if climb_ended_at is None and altitude_error <= .15:
                    climb_ended_at = elapsed
                if climb_ended_at is None:
                    phase = "beta_climb"
                    dt = .05 if previous_stamp is None else min(.2, stamp - previous_stamp)
                    values = beta_takeoff_velocity(state.position_ned[2], target_z, previous_vz, dt)
                elif (abs(altitude_error) <= .15 and abs(state.velocity_ned[2]) <= .25
                      and abs(yaw_error) <= math.radians(25)):
                    handoff_at = elapsed
                else:
                    phase = "beta_align"
                    values = (0., 0., 0., yaw_rate)

            action = None
            count["missing_gate"] += gate is None
            count["missing_lidar"] += depth is None
            actor_due = phase == "actor" and (next_actor_stamp is None or stamp >= next_actor_stamp)
            if actor_due and depth is not None:
                # Advance on the model's simulation-time cadence after VEL handoff.
                scheduled_stamp = stamp if next_actor_stamp is None else next_actor_stamp
                periods = math.floor((stamp - scheduled_stamp) / POLICY_PERIOD_S) + 1
                next_actor_stamp = scheduled_stamp + periods * POLICY_PERIOD_S
                scalars, target = actor_observations(
                    state, gate, route_offset, route_direction, 8. if output is not None else 3.,
                )
                action = actor.step(depth, scalars, target)
                count["actions"] += 1
                evidence.record_action(
                    state, action, target, gate=gate, gates=gates,
                    station=station, segment=centerline.index + 1,
                    offset=route_offset, heading=route_heading,
                )
            elif actor_due and output is None:
                actor.reset()

            if output is not None:
                if phase == "actor" and action is None:
                    output.check()
                    count["skipped_publications"] += actor_due
                else:
                    if phase == "actor":
                        vx, vy, vz = map(float, action)
                        values = (vx, vy, -vz, yaw_rate)
                    output.publish(state.metadata, count["commands"], values)
                    count["commands"] += 1
                    count["native_commands"] += phase == "actor"
                    previous_vz, previous_stamp = values[2], stamp
                    evidence.record_command(
                        state, elapsed, values, phase, action,
                        gate_track.crossed if gate_track is not None else 0,
                    )
            time.sleep(max(0., .05 - (time.monotonic() - tick)))
    except KeyboardInterrupt:
        pass
    except Exception as error:
        fault = str(error) or type(error).__name__
    finally:
        try:
            stack.close()
        except Exception as error:
            fault = fault or str(error) or type(error).__name__

    summary = {**count, "actor_commands": count["native_commands"],
               **(inputs.diagnostics() if inputs is not None else {}),
               **provenance, "fault": fault, "topics": initial_topics,
               "state_health": dict(state_health),
               "beta_takeoff_target_z_ned": target_z, "beta_climb_ended_s": climb_ended_at,
               "beta_actor_handoff_s": handoff_at,
               "gate_input_mode": "zero" if args.zero_gates else "stereo",
               "policy_period_s": POLICY_PERIOD_S,
               "vel_acceleration_setting": VEL_ACCELERATION,
               "estimated_gate_crossings": gate_track.crossed if gate_track is not None else None,
               "last_position_ned": last_state.position_ned if last_state is not None else None,
               "mode": "continuous native actor VEL" if args.continuous else "read-only",
               "official_result": "UNKNOWN"}
    if evidence.started:
        try:
            evidence.write_summary(summary)
        except RuntimeError as error:
            print(error, file=sys.stderr)
            fault = fault or str(error)
            summary["fault"] = fault
    print(json.dumps(summary))
    return 0 if fault is None and count["actions"] and (not args.continuous or count["native_commands"]) else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--centerline", required=True, type=Path, action="append",
                        help="native waypoints YAML in UE4 world NED (repeat in course order)")
    parser.add_argument("--zero-gates", action="store_true", help="keep gate input zero during a centerline comparison")
    parser.add_argument("--duration", type=float, help="optional run duration in seconds")
    parser.add_argument("--continuous", "--native-actor", dest="continuous", action="store_true",
                        help="use beta takeoff and send the actor's XYZ velocities directly")
    args = parser.parse_args()
    if args.duration is None and not args.continuous:
        args.duration = 9.
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be positive and finite")
    try:
        centerline = CenterlineCourse(Centerline.from_yaml(path) for path in args.centerline)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    return run(args, centerline)


if __name__ == "__main__":
    raise SystemExit(main())
