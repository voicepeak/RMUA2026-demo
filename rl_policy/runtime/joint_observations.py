"""Live sensor inputs for the recurrent joint PPO actor."""
from collections import Counter
from pathlib import Path
import threading
import time

import numpy as np

from adapters.ros_noetic.lidar_cloud import decode_xyz
from adapters.ros_noetic.stereo_images import decode_image
from estimation.geometry import rotation
from estimation.history import HistoryUnavailable
from perception.gate_geometry.sparse_gate import sparse_gate_candidates
from perception.stereo_depth.geometry import load_nominal_rig
from perception.stereo_depth.pairing import StereoPairBuffer
from rl_policy.runtime.gate_route import WorldGate


def depth_panorama(points):
    ranges = np.linalg.norm(points, axis=1)
    valid = ranges >= .3
    points, ranges = points[valid], ranges[valid]
    pitch = np.degrees(np.arcsin(np.clip(-points[:, 2] / ranges, -1, 1)))
    yaw = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    row = np.floor((40 - pitch) * (20 / 59)).astype(int)
    col = np.floor((yaw + 180) * (80 / 360)).astype(int) % 80
    valid = (row >= 0) & (row < 20)
    depth = np.full((20, 80), 30., dtype=np.float32)
    np.minimum.at(depth, (row[valid], col[valid]), ranges[valid])
    return (depth / 30)[None, None]


def actor_observations(state, gate, route_offset, route_direction, speed):
    position = np.asarray(state.position_ned)
    body_to_world = rotation(state.orientation_wxyz)
    c, s = body_to_world[:2, 0]
    c, s = np.array([c, s]) / np.hypot(c, s)
    world_from_yaw = np.array(((c, -s, 0), (s, c, 0), (0, 0, 1.)))
    offset = route_offset @ world_from_yaw
    distance = np.linalg.norm(offset)
    state_vector = np.r_[np.asarray(state.velocity_ned) @ world_from_yaw,
                         speed * route_direction @ world_from_yaw, body_to_world[2],
                         distance, offset / (distance + 1e-6), .5]
    gate_vector = np.zeros(6)
    if gate is not None:
        gate_vector = np.r_[np.clip((gate.center - position) @ world_from_yaw / [24, 6, 4], -2, 2),
                            gate.normal @ world_from_yaw]
    return state_vector[None].astype(np.float32), gate_vector[None].astype(np.float32)


class JointObservations:
    # Images are used for static landmarks at their own pose, not as current
    # control-state measurements. Keep the history lookup and source age bounded.
    gate_age_s = .5
    cloud_age_s = .2

    def __init__(self, sensors, settings=None):
        import cv2
        import rospy
        from sensor_msgs.msg import Image, PointCloud2

        cv2.setNumThreads(1)
        self.sensors = sensors
        self.rig = load_nominal_rig(settings or Path(__file__).resolve().parents[2] / "configs/simulator_settings.json")
        self.lock = threading.Lock()
        self.pending = {}
        self.pairing = StereoPairBuffer(wall_ttl_s=.35)
        self.gates = ()
        self.depth = None
        self.next_cloud = None
        self.counts = dict(pairs=0, gate_detections=0, pose_rejections=0, clouds=0)
        self.pose_rejections = Counter()
        self.subscribers = [
            rospy.Subscriber("/airsim_node/drone_1/front_" + side + "/Scene", Image,
                             self.receive, callback_args=side, queue_size=1, buff_size=4000000)
            for side in ("left", "right")
        ]
        self.subscribers.append(rospy.Subscriber("/airsim_node/drone_1/lidar", PointCloud2, self.receive,
                                                 callback_args="lidar", queue_size=1, buff_size=4000000))

    def receive(self, message, name):
        with self.lock:
            self.pending[name] = (message, time.monotonic())

    def close(self):
        for subscriber in self.subscribers:
            subscriber.unregister()

    def read(self, state):
        with self.lock:
            batch, self.pending = self.pending, {}
        stamp, epoch = state.metadata.stamp, state.metadata.epoch
        if epoch != self.pairing.epoch:
            self.pairing.reset(epoch)
            self.gates = ()
            self.depth = self.next_cloud = None
        if "lidar" in batch:
            self.next_cloud = decode_xyz(batch["lidar"][0], epoch, self.cloud_age_s)
            self.counts["clouds"] += 1
        if self.next_cloud and self.next_cloud.metadata.stamp <= stamp:
            cloud, self.next_cloud = self.next_cloud, None
            if cloud.metadata.current(stamp, epoch):
                self.depth = cloud.metadata, depth_panorama(self.rig.lidar_pose.to_body(cloud.points))
        for side in ("left", "right"):
            if side in batch:
                message, arrival = batch[side]
                frame = decode_image(message, side, epoch, self.gate_age_s)
                self.pairing.add(side, frame, arrival)
        pair = self.pairing.pop(stamp, time.monotonic())
        if pair is not None:
            self.counts["pairs"] += 1
            self.update_gates(pair, epoch)
        gates = tuple(gate for gate in self.gates
                      if gate.observations >= 2 and 0 <= stamp - gate.stamp < self.gate_age_s)
        return gates, self.current_depth(state)

    def current_depth(self, state):
        depth = self.depth
        stamp, epoch = state.metadata.stamp, state.metadata.epoch
        return depth[1] if depth is not None and depth[0].current(stamp, epoch) else None

    def diagnostics(self):
        return {**self.counts, "pose_rejection_reasons": dict(self.pose_rejections),
                "stereo_pair_events": dict(self.pairing.events)}

    def update_gates(self, pair, epoch):
        try:
            with self.sensors.lock:
                now, wall = self.sensors.clock.stamp, time.monotonic()
                if self.sensors.fault or not pair.metadata.current(now, self.sensors.clock.epoch):
                    raise HistoryUnavailable("STALE_GATE_SOURCE")
                pose = self.sensors.pose_history.lookup(pair.metadata.stamp, now, wall, epoch)
        except HistoryUnavailable as error:
            self.counts["pose_rejections"] += 1
            self.pose_rejections[str(error)] += 1
            return
        body_to_world = rotation(pose.orientation_wxyz)
        candidates = sparse_gate_candidates(pair.left, pair.right, self.rig)
        self.counts["gate_detections"] += len(candidates)
        stamp = pair.metadata.stamp
        previous = [gate for gate in self.gates if 0 < stamp - gate.stamp < self.gate_age_s]
        updated = []
        for candidate in candidates:
            center = np.asarray(pose.position_ned) + body_to_world @ candidate.center_body
            normal = body_to_world @ candidate.normal_body
            if any(np.linalg.norm(center - gate.center) < 2 for gate in updated):
                continue
            matches = [(np.linalg.norm(center - gate.center), i)
                       for i, gate in enumerate(previous) if normal @ gate.normal > .9]
            distance, index = min(matches, default=(np.inf, 0))
            observations = 1
            if distance < 2.:
                old = previous.pop(index)
                center = .5 * (center + old.center)
                normal += old.normal
                normal /= np.linalg.norm(normal)
                observations += old.observations
            updated.append(WorldGate(stamp, center, normal, observations))
        self.gates = tuple(updated + previous)


class JointActor:
    def __init__(self, model):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(model), options, providers=["CPUExecutionProvider"])
        if {i.name: i.shape for i in self.session.get_inputs()} != {
            "depth": [1, 1, 20, 80], "state": [1, 14], "gate": [1, 6], "hx": [1, 192],
        }:
            raise ValueError("expected a batch-one joint PPO actor")
        self.reset()

    def reset(self):
        self.hidden = np.zeros((1, 192), dtype=np.float32)

    def step(self, depth, state, gate):
        action, hidden = self.session.run(["act", "next_hx"],
                                          {"depth": depth, "state": state, "gate": gate, "hx": self.hidden})
        if (action.shape != (1, 3) or hidden.shape != self.hidden.shape
                or not np.isfinite(action).all() or not np.isfinite(hidden).all()):
            raise ValueError("joint PPO returned an invalid action")
        self.hidden = hidden
        return action[0]
