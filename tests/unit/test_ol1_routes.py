import csv
import json
from pathlib import Path
import struct
import unittest

from tools.diagnostics.ol1_routes import snapshot
from tools.diagnostics.verify_ol1_routes import compare, digest, indexed


class RouteSurveyTests(unittest.TestCase):
    def test_snapshot_reads_actor_root_and_rejects_reused_root(self):
        memory = bytearray(0x90000)
        globals_ = {0x719F540: 0x10000, 0x71A1C18: 0x11000}

        def read(addr, fmt):
            if addr in globals_:
                return (globals_[addr],)
            return struct.unpack_from('<' + fmt, memory, addr)

        def put(addr, fmt, *values):
            struct.pack_into('<' + fmt, memory, addr, *values)

        put(0x1119C, 'i', 123)
        put(0x10308, 'Qii', 0x12000, 9, 9)
        put(0x12000, '18s', 'Pending1'.encode('utf-16-le'))
        put(0x10250, 'Qii', 0x13000, 12, 12)
        for road in range(1, 13):
            spline = 0x20000 + road * 0x1000
            actor, root = spline + 0x500, spline + 0x800
            put(0x13000 + (12-road)*24, 'i4xQi', road, spline, 2100)
            put(spline + 0x230, 'i', road)
            put(spline + 0x240, 'Qii', spline + 0x400, 1, 1)
            if road in (1, 3):
                put(spline + 0x2D0, 'Qii', spline + 0x410, 1, 1)
            put(spline + 0x400, 'Q', actor)
            put(actor + 0x130, 'Q', root)
            put(root + 0x1C0, '4f3f4x3f', 0, 0, 0, 1, road, 2, 3, 1, 1, 1)
        put(0x10290, 'Qii', 0x14000, 24, 24)
        for side in range(1, 25):
            spline = 0x30000 + side * 0x1000
            put(0x14000 + 16*(side-1), 'i4xQ', side, spline)
            put(spline + 0x240, 'Qii', spline + 0x400, 1, 1)
            put(spline + 0x400, 'Q', spline + 0x500)
            put(spline + 0x630, 'Q', spline + 0x800)
            put(spline + 0x9C0, '4f3f4x3f', 0, 0, 0, 1, side, 5, 6, 1, 1, 1)
        sample, sides = snapshot(read, 123)
        self.assertEqual(sides[-1]['gates'][0]['position_cm'], (24., 5., 6.))
        self.assertEqual(sample[-1]['gates'][0]['position_cm'], (12., 2., 3.))
        with self.assertRaisesRegex(ValueError, 'seed'):
            snapshot(read, 42)
        put(0x22630, 'Q', 0x21800)
        with self.assertRaisesRegex(ValueError, 'duplicate root'):
            snapshot(read, 123)

    def test_index_and_orientation_checks(self):
        a = dict(index=0, position_cm=[1, 0, 0], quaternion_xyzw=[0, 0, 0, 1], scale=[1]*3)
        with self.assertRaises(ValueError):
            indexed([dict(route_index=1, count=2, gates=[a, a])])
        with self.assertRaises(ValueError):
            compare({(1, 0): a}, {})
        b = dict(a, quaternion_xyzw=[0, 0, 0, -1])
        self.assertEqual(compare({1: a}, {1: b})['max_error']['rotation_deg'], 0)
        b.update(position_cm=[4, 4, 0], quaternion_xyzw=[0, 0, 1, 0])
        self.assertEqual(compare({1: a}, {1: b})['max_error'],
                         dict(position_cm=5, rotation_deg=180, scale=0))

    def test_saved_inventory(self):
        base = Path(__file__).resolve().parents[2] / 'docs/evidence/ol1_routes_20261229'
        report = json.loads((base / 'verification.json').read_text())
        self.assertEqual(digest(base / 'roots.csv'), report['roots_sha256'])
        with (base / 'roots.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 363)
        keys = [(int(r['route_index']), int(r['index'])) for r in rows]
        self.assertEqual(keys, [(g['route_index'], i) for g in report['routes'] for i in range(g['count'])])
        self.assertEqual(report['historical']['matched'], 63)
        self.assertEqual(len({tuple(r[a + '_cm'] for a in 'xyz') for r in rows}), len(rows))
