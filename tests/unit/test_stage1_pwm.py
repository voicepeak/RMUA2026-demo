import unittest
from types import SimpleNamespace

import numpy as np

from interfaces.contracts import Health
from tools.diagnostics.stage1_pwm import route, checked_plan, supervise, takeoff


class StagePwmTests(unittest.TestCase):
    def test_short_stop_and_full_route(self):
        for short in (True, False):
            rows = route(short)
            plan = checked_plan(rows, short)
            start = np.array([0., 0., .32])
            np.testing.assert_allclose(takeoff(start, rows[0, 1:4], 0.)[0], start)
            np.testing.assert_allclose(takeoff(start, rows[0, 1:4], 6.), plan.sample(0.), atol=1e-8)
            self.assertLess(np.max(abs(rows[:, 6])), 3.)
            self.assertLess(np.linalg.norm(plan.sample(plan.duration+1)[1]), 1e-8)
            with self.assertRaises(ValueError):
                checked_plan(rows, not short)
            rows[22, 2] += .05
            with self.assertRaises(ValueError):
                checked_plan(rows, short)

    def test_route_limits(self):
        v = np.zeros(3)
        state = SimpleNamespace(health=Health.OK, orientation_wxyz=(1.,0.,0.,0.),
                                angular_velocity_body=(0.,0.,0.), position_ned=v,
                                velocity_ned=v, metadata=SimpleNamespace(stamp=1.))
        self.assertEqual(supervise(state, v, v, True), 0.)
        with self.assertRaisesRegex(RuntimeError, 'TRACKING_LIMIT'):
            supervise(state, np.array([1.81,0,0]), v, False)
        for speed, short in [([4.1,0,0],True), ([22.1,0,0],False), ([1,0,4.1],False)]:
            state.velocity_ned = np.array(speed)
            with self.assertRaisesRegex(RuntimeError, 'FLIGHT_LIMIT'):
                supervise(state, v, state.velocity_ned, short)

    def test_freshness_and_pair_skew(self):
        from tools.diagnostics.stage1_pwm import StereoWatch
        watch = StereoWatch()
        self.assertFalse(watch.fresh(2., 3.))
        def frame(t):
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: t)),
                                   encoding='rgb8', width=1, height=1, step=3, data=b'abc')
        watch.receive(frame(3.), 'left')
        watch.receive(frame(3.01), 'right')
        self.assertIsNone(watch.latest)
        watch.receive(frame(3.011), 'left')
        self.assertEqual(watch.count, 1)
        now = watch.latest[0]+.01
        self.assertTrue(watch.fresh(now, 3.02))
        self.assertFalse(watch.fresh(now+.4, 3.02))
        self.assertFalse(watch.fresh(now, 3.42))
        self.assertFalse(watch.fresh(now, 2.95))

    def test_drag_budget(self):
        from planning.spacetime_local.curve_timing import CurveTiming
        from planning.spacetime_local.waypoint_curve import WaypointCurve
        curve = WaypointCurve([[0.,0.,0.],[500.,0.,0.]])
        timed = CurveTiming(curve, 20., accel=1.34, drag_per_m=.009)
        _, v, a = timed.sample(np.linspace(0.,timed.duration,1000))
        self.assertLessEqual(max(a[:,0]+.009*v[:,0]**2),1.35)
        for bad in (-.1, np.nan):
            with self.assertRaises(ValueError):
                CurveTiming(curve, 20., drag_per_m=bad)
            with self.assertRaises(ValueError):
                CurveTiming(curve, 20., vertical_limit=bad)
