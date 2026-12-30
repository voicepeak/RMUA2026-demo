"""Isolated simulator diagnostic. No live ROS or simulator required."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

from tools.diagnostics.stage1_vel import command, prepare


class StageOneDiagnostic(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as directory:
            prepare(Path(directory))
            cls.ref = np.load(Path(directory)/'reference.npy')

    def test_climb_and_braking_envelope(self):
        speed = np.linalg.norm(self.ref[:, 3:6], axis=1)
        self.assertGreater(self.ref[-1, 6], 1400.)
        self.assertLessEqual(np.max(abs(self.ref[:, 5])), 2.90001)
        self.assertTrue(np.all(np.diff(self.ref[:, 6]) >= 0.))
        self.assertTrue(np.all(abs(np.diff(speed**2)) <= 2*1.12*np.diff(self.ref[:, 6])+1e-7))
        np.testing.assert_allclose(speed[[0, -1]], 0., atol=1e-5)

    def test_projection_and_deviation_abort(self):
        state = SimpleNamespace(position_ned=self.ref[1000, :3], orientation_wxyz=(1., 0., 0., 0.))
        index, error, values = command(self.ref, 999, state)
        self.assertEqual(index, 1000)
        self.assertAlmostEqual(error, 0.)
        self.assertGreater(values[0], 0.)
        self.assertLessEqual(abs(values[2]), 3.25)
        state.position_ned = self.ref[1000, :3]+[0., 0., 10.]
        with self.assertRaisesRegex(RuntimeError, 'ROUTE_DEVIATION'):
            command(self.ref, 999, state)
