import json
import math
from pathlib import Path
import unittest

from tools.diagnostics.reconstruct_ol1 import enter_center, match, measure


BASE = Path(__file__).resolve().parents[2] / 'docs/evidence/ol1_reconstruction_20261230'


class ReconstructionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = json.loads((BASE / 'scene.json').read_bytes())

    def test_projection_and_duplicate_actor(self):
        q = math.sqrt(.5)
        gate = dict(position_cm=[100, 200, 300], quaternion_xyzw=[0, 0, q, q])
        self.assertLess(math.dist(enter_center(gate), [1, 12, 3]), 1e-10)
        box = dict(translation_ue_cm=[100, 1200, 300], actor='example')
        with self.assertRaises(ValueError):
            match([gate, gate], [box, box])
        with self.assertRaises(ValueError):
            match([gate], [dict(box, translation_ue_cm=[100, 200, 300])])

    def test_knots_and_index_direction(self):
        points = [dict(p=[i, 0, 0], leave=[1, 0, 0], arrive=[1, 0, 0]) for i in range(3)]
        length, errors = measure(points, [[1.0001, 0, 0], [.3, .2, 0]])
        self.assertAlmostEqual(length, 2)
        self.assertAlmostEqual(errors[0], 0)
        self.assertAlmostEqual(errors[1], .2)
        with self.assertRaises(ValueError):
            measure(points, [[0, 0, 0], [2, 0, 0]])

    def test_archived_scene(self):
        routes, sides = self.scene['routes'], self.scene['sides']
        self.assertEqual((len(routes), len(sides)), (12, 24))
        self.assertEqual(sum(len(s['roots']) for s in sides.values()), 108)
        self.assertEqual(sum(len(r['roots']) for r in routes.values()), 363)
        for r in routes.values():
            length, errors = measure(r['knots'], r['roots'])
            self.assertAlmostEqual(length, r['length_m'], delta=.00051)
            self.assertAlmostEqual(max(errors), r['max_error_m'])
        for track in [*routes.values(), *sides.values()]:
            self.assertEqual(len(track['roots']), len(track['enter']))
            for p, c in zip(track['roots'], track['enter']):
                self.assertAlmostEqual(math.dist(p, c), 10, delta=1e-5)
        html = (BASE / 'index.html').read_text()
        self.assertIn((BASE / 'scene.json').read_text().strip(), html)

    def test_stages_and_factory_directions(self):
        stages = self.scene['stages']
        pairs = [(1, 3), (3, 5), (5, 8), (8, 12), (12, 10), (10, 7)]
        self.assertEqual([s['factory_routes'] for s in stages], [[], [], [], [8], [12, 10], [10, 7]])
        self.assertEqual(len(stages), len(pairs))
        for stage, pair in zip(stages, pairs):
            self.assertEqual(tuple(leg['route'] for leg in stage['legs']), pair)
            self.assertAlmostEqual(math.dist(*stage['hub_gap']), stage['hub_chord_m'], delta=.00051)
            for i, leg in enumerate(stage['legs']):
                route = self.scene['routes'][str(leg['route'])]
                expected = list(range(len(route['roots'])))[::1 if i else -1]
                self.assertEqual(leg['main_indices'], expected)
                if stage['stage'] == 1:
                    self.assertEqual(expected, route['pending_queue'])
                branches = leg['inspection_branches']
                self.assertEqual(len(branches), 2 if leg['route'] in stage['factory_routes'] else 0)
                for j, branch in enumerate(branches):
                    side = self.scene['sides'][branch['name']]
                    distances = [math.dist(side['enter'][k], route['factory']) for k in branch['indices']]
                    self.assertEqual(distances[0] > distances[-1], j == 0)
