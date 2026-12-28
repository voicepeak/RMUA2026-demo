"""Offline coverage for the local manual survey, with no simulator or control publisher."""
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import threading
import time
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from evaluation.gate_survey.analysis import analyze, crossings, ocr, position_at
from evaluation.gate_survey.capture import Capture, camera_image, window_id
from evaluation.gate_survey.flight import motion, send, ZERO
from control.pwm_publisher.guard import CommandGuard
from estimation.clock import SensorClock


def hud(*scores):
    return [dict(file='hud/%d.png' % i, start=i*.1, end=i*.1+.02, score=s, state='State1')
            for i, s in enumerate(scores)]


def state(t, epoch=0):
    return dict(host=t, stamp=20.+2*t, ned=[10*t, 1., -3.], health='OK', epoch=epoch)


def image(t):
    return NS(header=NS(stamp=NS(to_sec=lambda: t)), height=1, width=1, step=3,
              encoding='bgr8', data=bytes([3, 2, 1]))


class GateSurveyTests(unittest.TestCase):
    def test_ocr_retains_raw_zero_and_rejects_ambiguous_digits(self):
        with TemporaryDirectory() as tmp, patch('evaluation.gate_survey.analysis.subprocess.run') as run:
            path = Path(tmp)/'hud.png'
            Image.new('RGB', (255, 320)).save(path)
            run.return_value = NS(returncode=0, stdout=b'Score: O\nTime: 12\n')
            row = ocr(path)
            self.assertTrue(row['corrected_zero'])
            self.assertEqual(row['score'], 0)
            self.assertIn('Score: O', row['raw'])
            run.return_value = NS(returncode=0, stdout=b'Score: 1O\n')
            self.assertIsNone(ocr(path)['score'])

    def test_control_mapping_and_bound(self):
        self.assertEqual(motion(set()), ZERO)
        self.assertEqual(motion({'w', 's', 'a', 'd', 'q', 'e'}), ZERO)
        self.assertEqual(motion({'space', 'q'}), (0., 0., 1., -20.))
        self.assertEqual(motion({'shift_r', 'c'}), (0., 0., -.25, 0.))
        self.assertAlmostEqual(math.hypot(*motion({'w', 'a', 'space'})[:3]), 1.)

    def test_control_guard_refuses_stale_sample_or_extra_subscriber(self):
        now = time.monotonic()
        clock = SensorClock()
        clock.observe(1., now)
        sensors = NS(clock=clock, lock=threading.Lock(), fault=None)
        sample = NS(metadata=NS(stamp=1., epoch=0))
        out = Mock()
        out.publisher.get_num_connections.return_value = 1
        with self.assertRaisesRegex(RuntimeError, 'STALE'):
            send(out, sensors, CommandGuard(0), 0, sample,
                 {'imu_callback_arrival_wall_monotonic': now-.2}, ZERO)
        out.publisher.get_num_connections.return_value = 2
        with self.assertRaisesRegex(RuntimeError, 'SUBSCRIBER'):
            send(out, sensors, CommandGuard(0), 0, sample,
                 {'imu_callback_arrival_wall_monotonic': now}, ZERO)
        out.publish.assert_not_called()

    def test_crop_targets_only_unambiguous_simulator(self):
        with patch('evaluation.gate_survey.capture.subprocess.run') as run:
            run.return_value.stdout = b' 0x11 "RMUA settings"\n 0xab "RMUA "\n'
            self.assertEqual(window_id(), '0xab')
            run.return_value.stdout += b' 0xcd "RMUA"\n'
            with self.assertRaisesRegex(RuntimeError, 'one visible'):
                window_id()

    def test_stereo_pairing_and_colour(self):
        capture = Capture(None, None)
        capture.receive(image(1.), 'left')
        capture.receive(image(1.012), 'right')
        self.assertIsNone(capture.pair())
        capture.receive(image(1.013), 'left')
        t, u, left, _ = capture.pair()
        self.assertAlmostEqual(t-u, .001)
        self.assertIsNone(capture.pair())
        self.assertEqual(camera_image(left, 'left').getpixel((0, 0)), (1, 2, 3))

    def test_no_auto_acceptance_for_uncertain_changes(self):
        for scores, expected in [([0, 0, 1, 1], 'candidate'), ([1, 1, None, 2, 2], 'hud_gap'),
                                 ([0, 0, 2, 2], 'jump_or_reset'), ([5, 5, 0, 0], 'jump_or_reset'),
                                 ([0, 0, 1, 0], 'unstable'), ([0, 0, 1], 'unstable')]:
            self.assertEqual(list(crossings(hud(*scores)))[0][2], expected)
        frames = hud(0, 0, 1, 1)
        frames[2]['state'] = 'State2'
        self.assertEqual(list(crossings(frames))[0][2], 'state_change')
        frames[2]['retries'] = 1
        self.assertEqual(list(crossings(frames))[0][2], 'hud_gap')

    def test_no_extrapolation_or_cross_reset(self):
        a, b = state(0.), state(.04)
        for t in (-.1, .15):
            self.assertIsNone(position_at([a, b], [0., .04], t))
        for bad in (state(.04, 1), dict(b, health='LOST'), dict(b, stamp=21.)):
            self.assertIsNone(position_at([a, bad], [0., .04], .02))

    def test_files_realign_from_ocr_without_changing_trajectory(self):
        with TemporaryDirectory() as tmp:
            run = Path(tmp)
            def dump(name, rows):
                (run/name).write_text(''.join(json.dumps(r)+'\n' for r in rows))
            frames = hud(0, 0, 1, 1)
            dump('hud.jsonl', frames)
            samples = [state(i*.025) for i in range(14)]
            dump('trajectory.jsonl', [samples[0]]+samples)
            dump('stereo.jsonl', [dict(stamp=20.32, left='l.jpg', right='r.jpg')])
            def row():
                with (run/'score_events.csv').open() as f:
                    return next(csv.DictReader(f))
            with patch('evaluation.gate_survey.analysis.ocr',
                       side_effect=lambda p: dict(score=frames[int(p.stem)]['score'])):
                self.assertEqual(analyze(run)['candidates'], 1)
            first = row()
            self.assertEqual(first['status'], 'candidate')
            self.assertEqual(first['left'], 'l.jpg')
            self.assertAlmostEqual(float(first['north_m']), 1.6)
            analyze(run, lag_ms=50)
            self.assertAlmostEqual(float(row()['north_m']), 1.1)
            analyze(run, lag_ms=500)
            self.assertEqual(row()['status'], 'pose_gap')
            self.assertEqual(row()['north_m'], '')


if __name__ == '__main__':
    unittest.main()
