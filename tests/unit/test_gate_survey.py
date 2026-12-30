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
from evaluation.gate_survey.capture import Capture, Preview, camera_image, screenshot, window_id
from evaluation.gate_survey.flight import (
    Flight, HighSpeedVelocityCommand, flight_limit, motion, overspeed, send, ZERO,
)
from control.pwm_publisher.guard import CommandGuard
from estimation.clock import SensorClock
from rl_policy.runtime.vel_output import VelOutput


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

    def test_high_speed_input_and_overspeed_limits(self):
        self.assertEqual(motion({'w', 'space'}, high_speed=True), (20., 0., 1., 0.))
        self.assertAlmostEqual(math.hypot(*motion({'w', 'a'}, high_speed=True)[:2]), 20.)
        self.assertEqual(motion({'shift_l', 'w'}, high_speed=True), (.25, 0., 0., 0.))
        self.assertTrue(overspeed((5., 0., 0.)))
        self.assertFalse(overspeed((20., 0., 1.), high_speed=True))
        self.assertTrue(overspeed((22.1, 0., 0.), high_speed=True))
        self.assertTrue(overspeed((0., 0., -4.1), high_speed=True))

    def test_twenty_mps_requires_high_speed_at_publish(self):
        now = time.monotonic()
        clock = SensorClock()
        clock.observe(1., now)
        sensors = NS(clock=clock, lock=threading.Lock(), fault=None)
        sample = NS(metadata=NS(stamp=1., epoch=0))
        raw = {'imu_callback_arrival_wall_monotonic': now}
        out = Mock()
        out.publisher.get_num_connections.return_value = 1
        values = motion({'w'}, high_speed=True)
        with self.assertRaises(ValueError):
            send(out, sensors, CommandGuard(0), 0, sample, raw, values)
        with self.assertRaises(ValueError):
            send(out, sensors, CommandGuard(0), 0, sample, raw, (20., 20., 0., 0.),
                 command_type=HighSpeedVelocityCommand)
        out.publish.assert_not_called()
        self.assertTrue(send(out, sensors, CommandGuard(0), 0, sample, raw, values,
                             command_type=HighSpeedVelocityCommand))
        out.publish.assert_called_once_with(sample.metadata, 0, (20., 0., 0., 0.), stop=False)

    def test_isolated_direct_mode_publishes_full_climb_and_emergency_stop(self):
        flight = Flight(None, high_speed=True, monitor_flight_limits=True)
        values = motion({'w', 'space'}, high_speed=True, vertical_speed=flight.vertical_speed)
        self.assertEqual(values, (20., 0., 20., 0.))
        self.assertEqual(motion({'shift_l', 'c'}, high_speed=True, vertical_speed=flight.vertical_speed),
                         (0., 0., -.25, 0.))
        now = time.monotonic()
        clock = SensorClock()
        clock.observe(1., now)
        sensors = NS(clock=clock, lock=threading.Lock(), fault=None)
        sample = NS(metadata=NS(stamp=1., epoch=0))
        raw = {'imu_callback_arrival_wall_monotonic': now}
        publisher = Mock()
        publisher.get_num_connections.return_value = 1
        rospy = NS(Time=NS(from_sec=lambda stamp: stamp))
        out = VelOutput(rospy, lambda: NS(header=NS()), publisher, Mock(), acceleration=flight.acceleration)
        with self.assertRaises(ValueError):
            send(out, sensors, CommandGuard(0), 0, sample, raw, values,
                 command_type=HighSpeedVelocityCommand)
        self.assertTrue(send(out, sensors, CommandGuard(0), 0, sample, raw, values,
                             command_type=flight.command_type))
        self.assertTrue(send(out, sensors, CommandGuard(0), 1, sample, raw, ZERO,
                             command_type=flight.command_type, stop=True))
        move, brake = [call.args[0] for call in publisher.publish.call_args_list]
        self.assertEqual((move.vx, move.vz, move.va, move.stop), (20., 20., 8, 0))
        self.assertEqual((brake.vx, brake.vy, brake.vz, brake.yawRate, brake.va, brake.stop),
                         (0., 0., 0., 0., 8, 1))

    def test_high_speed_exit_records_trigger_sample(self):
        sample = NS(metadata=NS(stamp=2.), orientation_wxyz=(1., 0., 0., 0.),
                    velocity_ned=(9.46, 0., -1.), angular_velocity_body=(0., 0., 0.))
        self.assertIsNone(flight_limit(sample, high_speed=True))
        self.assertEqual(flight_limit(sample)['exceeded'], ['speed'])
        sample.orientation_wxyz = (math.cos(.18), 0., math.sin(.18), 0.)
        event = flight_limit(sample, high_speed=True)
        self.assertEqual(event['exceeded'], ['tilt'])
        self.assertEqual(event['stamp'], 2.)
        self.assertAlmostEqual(event['tilt_degrees'], math.degrees(.36))
        self.assertAlmostEqual(event['horizontal_speed_m_s'], 9.46)

    def test_isolated_monitor_keeps_first_sample_for_each_limit(self):
        sample = NS(metadata=NS(stamp=2.), orientation_wxyz=(1., 0., 0., 0.),
                    velocity_ned=(6.6, 0., -.6), angular_velocity_body=(0., 0., 1.63))
        protected = Flight(None, high_speed=True)
        with self.assertRaisesRegex(RuntimeError, 'FLIGHT_LIMIT'):
            protected._check_flight_limits(sample)
        self.assertEqual(protected.limit_event['exceeded'], ['angular_speed'])

        monitor = Flight(None, high_speed=True, monitor_flight_limits=True)
        monitor._check_flight_limits(sample)
        sample.metadata.stamp = 3.
        sample.velocity_ned = (23., 0., 0.)
        monitor._check_flight_limits(sample)
        self.assertIsNone(monitor.limit_event)
        self.assertEqual(monitor.observed_flight_limits['angular_speed']['stamp'], 2.)
        self.assertEqual(monitor.observed_flight_limits['speed']['stamp'], 3.)

    def test_practice_pause_disarms_without_exiting(self):
        flight = Flight(None, high_speed=True, monitor_flight_limits=True, pause_on_sensor_loss=True)
        flight.active = flight.ready = True
        flight.arm.set()
        flight.intent = (1., (20., 0., 0., 0.))
        flight.sent = 5
        flight._pause_control('STATE_DEGRADED', 2.)
        flight._pause_control('STALE_IMU', 3.)
        self.assertFalse(flight.stop.is_set())
        self.assertFalse(flight.active or flight.ready or flight.arm.is_set())
        self.assertEqual(flight.intent, (3., ZERO))
        self.assertEqual(flight.pause_reason, 'STALE_IMU')
        self.assertEqual(flight.sensor_pauses, [dict(reason='STATE_DEGRADED', host=2., commands=5)])

    def test_crop_targets_only_unambiguous_simulator(self):
        with patch('evaluation.gate_survey.capture.subprocess.run') as run:
            run.return_value.stdout = b' 0x11 "RMUA settings"\n 0xab "RMUA "\n'
            self.assertEqual(window_id(), '0xab')
            run.return_value.stdout += b' 0xcd "RMUA"\n'
            with self.assertRaisesRegex(RuntimeError, 'one visible'):
                window_id()

    def test_screenshot_retries_invalid_frame_and_keeps_crop_geometry(self):
        with patch('evaluation.gate_survey.capture.subprocess.run') as run, \
                patch('evaluation.gate_survey.capture.decode_xwd') as decode:
            run.return_value = NS(returncode=0, stdout=b'xwd')
            valid = Image.new('RGB', (1280, 720))
            valid.putpixel((1025, 0), (1, 2, 3))
            decode.side_effect = [ValueError('unsupported XWD format'), valid]
            crop, _, _, retries = screenshot('0xab')
        self.assertEqual((crop.size, crop.getpixel((0, 0)), retries), ((255, 320), (1, 2, 3), 1))
        self.assertEqual(run.call_count, 2)

    def test_stereo_pairing_and_colour(self):
        capture = Capture(None, None)
        capture.receive(image(1.), 'left')
        capture.receive(image(1.012), 'right')
        self.assertIsNone(capture.pair())
        capture.receive(image(1.013), 'left')
        t, u, left, _, _ = capture.pair()
        self.assertAlmostEqual(t-u, .001)
        self.assertIsNone(capture.pair())
        self.assertEqual(camera_image(left, 'left').getpixel((0, 0)), (1, 2, 3))

    def test_camera_unpack_skips_alpha_and_row_padding(self):
        for encoding, expected in [('bgr8', (3, 2, 1)), ('bgra8', (3, 2, 1)),
                                   ('rgb8', (1, 2, 3)), ('rgba8', (1, 2, 3)),
                                   ('mono8', (1, 1, 1))]:
            with self.subTest(encoding=encoding):
                msg = image(1.)
                msg.encoding, msg.step, msg.height = encoding, 5, 2
                msg.data = bytes([0]*5 + [1, 2, 3, 4, 5])
                self.assertEqual(camera_image(msg, 'left').getpixel((0, 1)), expected)

    def test_preview_updates_without_writer_and_keeps_only_latest_pair(self):
        capture = Capture(None, None)
        worker = threading.Thread(target=capture._preview, daemon=True)
        worker.start()
        try:
            for stamp in (1., 1.06, 1.12):
                capture.receive(image(stamp), 'left')
                capture.receive(image(stamp), 'right')
                deadline = time.monotonic() + 2.
                while not capture.pending or capture.pending[-1][0] != stamp:
                    self.assertIsNone(capture.fault)
                    self.assertLess(time.monotonic(), deadline)
                    time.sleep(.005)
                self.assertEqual(capture.preview.stamp, stamp)
                self.assertEqual(capture.preview.image.size, (480, 360))
                self.assertEqual(len(capture.pending), 1)
                self.assertFalse(capture.fresh(time.monotonic(), stamp))
        finally:
            capture.stop.set()
            worker.join(1)
        self.assertFalse(worker.is_alive())

    def test_preview_cannot_mask_stalled_writer_or_stale_camera(self):
        capture = Capture(None, None)
        capture.preview = Preview(10., None, 5.)
        capture.saved = (9.9, 4.9)
        self.assertTrue(capture.fresh(10.1, 5.1))
        self.assertFalse(capture.fresh(10.31, 5.1))
        self.assertFalse(capture.fresh(10.1, 5.31))
        self.assertFalse(capture.fresh(10.1, 4.94))
        capture.preview = Preview(9.6, None, 5.)
        self.assertFalse(capture.fresh(10.1))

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
