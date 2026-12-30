import unittest
from pathlib import Path

import numpy as np

from adapters.ros_noetic.pwm_experiment import run_experiment
from control.trajectory_reference import SampledReference, bounded_round_trip
from tools.diagnostics.pwm_migration import probe


class PwmMigrationTests(unittest.TestCase):
    def test_ned_round_trip(self):
        plan = probe()
        np.testing.assert_allclose(plan.sample(0.), 0.)
        np.testing.assert_allclose(plan.sample(4.)[0], [0.,0.,-1.])
        self.assertAlmostEqual(np.linalg.norm(plan.sample(8.5)[0]-[0.,0.,-1.]), .8)
        self.assertGreater(plan.sample(6.)[1][0], .35)
        self.assertLess(plan.sample(11.)[1][0], -.35)
        np.testing.assert_allclose(plan.sample(19.), [[0.,0.,-1.],[0.]*3,[0.]*3], atol=1e-8)
        with self.assertRaises(ValueError):
            plan.sample(float('nan'))

    def test_invalid_or_unbounded_table(self):
        for i, j, value in [(1, 0, 0.), (5, 1, np.nan), (100, 2, .01), (500, 1, 2.),
                            (5, 4, 2.), (200, 7, 2.), (-1, 5, .1)]:
            rows = probe().rows.copy()
            rows[i,j] = value
            with self.assertRaises(ValueError):
                bounded_round_trip(rows)
        with self.assertRaises(ValueError):
            SampledReference(probe().rows[::3])

    def test_experiment_modes_cannot_mix(self):
        for extra in (dict(braking=True), dict(departure=True), dict(round_trip=True),
                      dict(step=True), dict(control_hz=50), dict(sensor_fault='GPS_ZERO')):
            with self.assertRaisesRegex(ValueError, 'trajectory probe'):
                run_experiment(Path('.'), (), .3, hover_seconds=18, stationary_bootstrap=True,
                               trajectory_probe=True, **extra)
