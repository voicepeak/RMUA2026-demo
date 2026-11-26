from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from interfaces.contracts import Metadata
from perception.gate_geometry.sparse_gate import sparse_gate_candidates
from perception.stereo_depth.geometry import load_nominal_rig
from perception.stereo_depth.pairing import ImageFrame
from rl_policy.evaluation.official_joint_probe import beta_takeoff_velocity, velocity_message
from rl_policy.runtime.centerline import Centerline, CenterlineCourse
from rl_policy.runtime.gate_route import ObservedGateRoute, WorldGate
from rl_policy.runtime.joint_observations import actor_observations, depth_panorama


class JointObservationTests(unittest.TestCase):
    def test_sparse_stereo_recovers_both_visible_gates(self):
        settings = Path(__file__).resolve().parents[2] / "configs/simulator_settings.json"
        rig = load_nominal_rig(settings)
        endpoints = np.array([[18., -4.5, -5.], [18., -4.5, -1.],
                              [18., 4.5, -5.], [18., 4.5, -1.],
                              [36., -2.5, -6.], [36., -2.5, -2.],
                              [36., 6.5, -6.], [36., 6.5, -2.]])
        frames = []
        for camera in (rig.left, rig.right):
            pixels, _, valid = camera.project_body(endpoints)
            self.assertTrue(valid.all())
            image = np.zeros((camera.height, camera.width, 3), dtype=np.uint8)
            rail = np.rint(pixels).astype(int)
            for top, bottom in zip(rail[::2], rail[1::2]):
                cv2.line(image, tuple(top), tuple(bottom), (0, 0, 255), 3)
            frames.append(ImageFrame(Metadata(10., 10.35, 0, camera.name, camera.name), "bgr8", image))
        first, second = sparse_gate_candidates(*frames, rig)
        np.testing.assert_allclose(first.center_body, (18., 0., -3.), atol=1.)
        np.testing.assert_allclose(first.normal_body, (1., 0., 0.), atol=.13)
        np.testing.assert_allclose(second.center_body, (36., 2., -4.), atol=3.)
        wrong_time = replace(frames[1], metadata=replace(frames[1].metadata, stamp=10.01))
        self.assertEqual(sparse_gate_candidates(frames[0], wrong_time, rig), ())

    def test_panorama_has_training_layout_and_nearest_return(self):
        depth = depth_panorama(np.array([[9., 0., 0.], [3., 0., 0.], [-15., 0., 0.]]))
        self.assertEqual(depth.shape, (1, 1, 20, 80))
        self.assertAlmostEqual(float(depth[0, 0, 13, 40]), .1)
        self.assertAlmostEqual(float(depth[0, 0, 13, 0]), .5)
        self.assertEqual(np.count_nonzero(depth < 1), 2)

    def test_model_observations_follow_yaw_frame(self):
        half = np.sqrt(.5)
        state = SimpleNamespace(position_ned=(0., 0., -1.), velocity_ned=(0., 2., 0.),
                                orientation_wxyz=(half, 0., 0., half))
        gate = WorldGate(10., np.array([0., 24., -3.]), np.array([0., 1., 0.]))
        scalars, target = actor_observations(state, gate, np.zeros(3), np.array([0., 1., 0.]), 3.)
        np.testing.assert_allclose(scalars[0, :3], (2., 0., 0.), atol=1e-6)
        np.testing.assert_allclose(scalars[0, 6:9], (0., 0., 1.), atol=1e-6)
        np.testing.assert_allclose(target[0], (1., 0., -.5, 1., 0., 0.), atol=1e-6)

    def test_missing_gate_does_not_change_centerline_state_on_bend(self):
        centerline = Centerline([(0., 0., -3.), (10., 0., -3.), (10., 0., -3.), (10., 20., -3.)])
        position = (12., 7., -3.)
        state = SimpleNamespace(position_ned=position, velocity_ned=(0., 8., 0.),
                                orientation_wxyz=(1., 0., 0., 0.))
        offset, direction, station = centerline.project(position)
        np.testing.assert_array_equal(offset, (-2., 0., 0.))
        np.testing.assert_array_equal(direction, (0., 1., 0.))
        self.assertAlmostEqual(station, 17.)

        gate = WorldGate(10., np.array([10., 20., -3.]), np.array([0., 1., 0.]))
        visible_state, target = actor_observations(state, gate, offset, direction, 8.)
        missing_state, missing_gate = actor_observations(state, None, offset, direction, 8.)
        self.assertTrue(np.any(target))
        np.testing.assert_array_equal(missing_gate, np.zeros((1, 6)))
        np.testing.assert_array_equal(missing_state, visible_state)
        np.testing.assert_array_equal(missing_state[0, 3:6], (0., 8., 0.))
        self.assertEqual(missing_state[0, 9], 2.)

    def test_centerline_course_switches_in_order_at_shared_endpoint(self):
        first = Centerline([(0., 0., -3.), (10., 0., -3.)])
        second = Centerline([(10., 0., -3.), (10., 10., -3.)])
        course = CenterlineCourse([first, second])
        _, direction, _ = course.project((10., 5., -3.))
        np.testing.assert_array_equal(direction, (1., 0., 0.))
        self.assertEqual(course.index, 0)
        course.project((9., 0., -3.))
        _, direction, station = course.project((10., 6., -3.))
        self.assertEqual(course.index, 1)
        self.assertEqual(station, 16.)
        np.testing.assert_array_equal(direction, (0., 1., 0.))

    def test_switches_to_prefetched_gate_at_plane(self):
        first = WorldGate(9.9, np.array([24., 0., -3.]), np.array([.99, -.15, 0.]), 2)
        second = WorldGate(9.9, np.array([39., -10., -7.]), np.array([.8, -.6, 0.]), 2)
        route = ObservedGateRoute(first)
        route.observe((first, second), (20., 0., -3.))
        self.assertIs(route.target, first)
        route.observe((), (24., 0., -3.))
        self.assertIs(route.target, second)
        self.assertEqual(route.crossed, 1)

    def test_reacquires_visible_gate_after_unobserved_successor(self):
        first = WorldGate(9., np.array([24., 0., -3.]), np.array([1., 0., 0.]), 2)
        ahead = WorldGate(10., np.array([63., 3., -6.]), np.array([1., 0., 0.]), 2)
        route = ObservedGateRoute(first)
        route.observe((ahead,), (22., 0., -3.))
        self.assertIsNone(route.next_gate)
        route.observe((ahead,), (40., 1., -4.))
        self.assertIs(route.target, ahead)
        self.assertEqual(route.crossed, 1)

    def test_gate_tracker_accepts_delayed_successor(self):
        gate = WorldGate(9.9, np.array([65., 0., -3.]), np.array([1., 0., 0.]), 3)
        route = ObservedGateRoute(gate)
        position = (70., 3., -3.)
        route.observe((), position)
        self.assertEqual(route.crossed, 1)
        self.assertIsNone(route.target)

        successor = WorldGate(10., np.array([86., 0., -3.]), np.array([1., 0., 0.]), 3)
        route.observe((successor,), position)
        self.assertIs(route.target, successor)
        self.assertFalse(route.past_current_gate)
        self.assertEqual(route.crossed, 1)

    def test_beta_recon_climb_stays_vertical_and_ramps_speed(self):
        first = beta_takeoff_velocity(.3, -1.25, 0., .05)
        np.testing.assert_allclose(first, (0., 0., .3, 0.))
        self.assertEqual(beta_takeoff_velocity(.2, -1.25, .3, .1), (0., 0., .6, 0.))
        self.assertEqual(beta_takeoff_velocity(-1.1, -1.25, .6, .1), (0., 0., .4, 0.))
        with self.assertRaises(ValueError):
            beta_takeoff_velocity(.3, -1.25, 0., -.01)

    def test_velocity_message_keeps_all_command_components(self):
        rospy = SimpleNamespace(Time=SimpleNamespace(from_sec=lambda stamp: stamp))
        msg = velocity_message(rospy, lambda: SimpleNamespace(header=SimpleNamespace()),
                               10., 7, (13., -2., .5, 0.))
        self.assertEqual((msg.vx, msg.vy, msg.vz, msg.yawRate), (13., -2., .5, 0.))
        self.assertEqual((msg.header.stamp, msg.header.seq, msg.va, msg.stop), (10., 7, 4, 0))


if __name__ == "__main__":
    unittest.main()
