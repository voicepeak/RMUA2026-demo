"""Local OL1 diagnostic checks. The sibling platform checkout is optional."""
import os
import unittest
from pathlib import Path

from tools.diagnostics.ol1_sim import ORIGIN_CM, build, ned_m, physics_check, ue_m

PLATFORM = Path(os.environ.get('RMUA_PLATFORM', Path(__file__).resolve().parents[3] / 'rmua2026-platform'))


@unittest.skipUnless((PLATFORM / 'foundation/map_scene.py').is_file(), 'requires local platform checkout')
class OL1MapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim, cls.params, cls.scene = build(PLATFORM)
        cls.road = cls.scene['routes']['1']

    def test_full_box_crossing_and_parallel_miss(self):
        boxes = self.sim.gate_volumes
        self.assertEqual(len(boxes.keys), 471)
        k = boxes.keys.index(('1_1', 32))
        center = boxes.center[k]
        forward, side, _ = boxes.axes[k]

        def entries(p, q):
            return [hit['fraction'] for hit in boxes.crossings_ned(ned_m(p), ned_m(q), origin_ue_cm=ORIGIN_CM)
                    if hit['track'] == '1_1' and hit['index'] == 32]

        start, end = center - 12*forward, center + 12*forward
        self.assertAlmostEqual(entries(start, end)[0], (12-9.9)/24)
        self.assertEqual(entries(start + 7*side, end + 7*side), [])
        self.assertEqual(entries(center, end), [])
        self.assertEqual(entries(start, start), [])

    def test_physics_controls(self):
        trials = physics_check(self.sim, self.params, self.road)['trials']
        along = trials['along']
        self.assertIsNone(along['collision'])
        self.assertEqual([(e['track'], e['index']) for e in along['entries']], [('1_1', 31)])
        self.assertAlmostEqual(ue_m(along['final_ned_m'])[0] - self.road['enter'][32][0], 15)
        self.assertEqual(trials['sideways']['collision']['mesh'], 'Segment')
        self.assertTrue(1 < trials['sideways']['elapsed_s'] < 1.1)
