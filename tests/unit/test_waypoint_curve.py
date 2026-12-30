"""Planning and scoring checks for the local waypoint flight experiment."""
import json
import unittest

import numpy as np

from planning.spacetime_local.waypoint_curve import WaypointCurve
from tools.diagnostics.follow_ol1 import SCENE, closest, plan_inputs, waypoints


class WaypointTests(unittest.TestCase):
    def test_cruise_through_points_and_hold(self):
        points = np.array([[0., 0., 0.], [40., 1., 0.], [80., 2., -4.]])
        plan = WaypointCurve(points)
        np.testing.assert_allclose(plan.path(plan.stations), points, atol=1e-12)
        p, v, a = plan.sample([-1., 0., plan.duration, plan.duration+1])
        np.testing.assert_allclose(p[::2], p[1::2])
        np.testing.assert_allclose([v, a], 0.)
        t = plan.ramp/2 + plan.stations[1]/plan.speed
        p, v, a = plan.sample(t)
        np.testing.assert_allclose(p, points[1], atol=1e-12)
        self.assertGreater(np.linalg.norm(v), 4.9)

    def test_derivatives_including_short_profile(self):
        for length in (1., 100.):
            plan = WaypointCurve([[0., 0., 0.], [length, 1., 1.]])
            t = np.linspace(.1, plan.duration-.1, 51)
            _, v, a = plan.sample(t)
            h = 1e-5
            right, left = plan.sample(t+h), plan.sample(t-h)
            np.testing.assert_allclose((right[0]-left[0])/(2*h), v, atol=1e-7)
            np.testing.assert_allclose((right[1]-left[1])/(2*h), a, atol=1e-7)

    def test_reject_degenerate_inputs(self):
        for points in ([[0]*3], [[1]*3]*2, [[0]*3, [1, np.nan, 0]], [[0]*2, [1]*2]):
            with self.assertRaises(ValueError):
                WaypointCurve(points)
        with self.assertRaises(ValueError):
            WaypointCurve([[0]*3, [1]*3], cruise=0.)

    def test_hub_guides_preserve_only_measured_targets_for_scoring(self):
        scene = json.loads(SCENE.read_bytes())
        for stage in range(1, 7):
            indices, points = waypoints(scene, stage=stage)
            self.assertEqual(indices[0][1], len(scene['routes'][str(indices[0][0])]['roots'])-1)
            knots, measured = plan_inputs(indices, points, True)
            self.assertEqual(len(knots), len(points)+4)
            curve = WaypointCurve(knots)
            np.testing.assert_allclose(curve.path(curve.stations[measured]), points, atol=1e-10)
            plain, ids = plan_inputs(indices, points, False)
            np.testing.assert_array_equal(plain[ids], points)

    def test_closest_between_ticks_and_stationary(self):
        actual = np.array([[0., 0., 0.], [2., 0., 0.], [2., 0., 0.]])
        np.testing.assert_allclose(closest([[1., .1, 0.], [3., 0., 0.]], actual),
                                   [[.5, .1], [1., 1.]])
