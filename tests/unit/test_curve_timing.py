"""Timing behavior and junction selection for the offline speed trials."""
import unittest

import numpy as np

from planning.spacetime_local.curve_timing import CurveTiming
from planning.spacetime_local.waypoint_curve import WaypointCurve
from tools.diagnostics.ol1_guides import enclosed_opening


class CurveTimingTests(unittest.TestCase):
    def test_straight_cruise_and_holds(self):
        curve = WaypointCurve([[0., 0., 0.], [500., 0., 0.]])
        timed = CurveTiming(curve, 15.)
        p, v, a = timed.sample([-1., 0., timed.duration/2, timed.duration, timed.duration+1.])
        np.testing.assert_allclose(p[:, 0], [-2., -2., 250., 502., 502.], atol=1e-7)
        np.testing.assert_allclose(v[:, 0], [0., 0., 15., 0., 0.], atol=1e-7)
        np.testing.assert_allclose(a, 0., atol=1e-7)

    def test_turn_braking_and_chain_rule(self):
        curve = WaypointCurve([[0., 0., 0.], [90., 0., 0.], [100., 0., 0.],
                               [100., 10., 0.], [100., 100., 0.]])
        timed = CurveTiming(curve, 12.)
        t = np.linspace(0., timed.duration, 1501)
        p, v, a = timed.sample(t)
        speed = np.linalg.norm(v, axis=1)
        distance = np.linalg.norm(p-[100., 0., 0.], axis=1)
        self.assertLess(speed[distance.argmin()], speed.max()/2)
        self.assertLess(speed[np.argmin(abs(p[:distance.argmin(), 0]-95.))], speed.max()*.6)
        self.assertTrue(np.all(np.diff(timed.distance(t)) >= 0.))
        self.assertLessEqual(speed.max(), 12.001)
        h = 2e-6
        left, right = timed.sample(t[1:-1]-h), timed.sample(t[1:-1]+h)
        np.testing.assert_allclose((right[0]-left[0])/(2*h), v[1:-1], atol=1e-6)
        np.testing.assert_allclose((right[1]-left[1])/(2*h), a[1:-1], atol=1e-6)

    def test_invalid_timing(self):
        curve = WaypointCurve([[0., 0., 0.], [3., 1., 0.]])
        for kwargs in (dict(cruise=0.), dict(cruise=10., accel=np.nan), dict(cruise=10., spacing=-1.)):
            with self.assertRaises(ValueError):
                CurveTiming(curve, **kwargs)

    def test_opening_ignores_unbounded_free_space(self):
        front = np.ones((20, 10))
        front[:5] = np.nan
        with self.assertRaises(ValueError):
            enclosed_opening(front)
        front[10:13, 3:6] = np.nan
        front[8, 7] = np.nan
        mask = enclosed_opening(front)
        self.assertEqual(mask.sum(), 9)
        self.assertTrue(mask[11, 4])
