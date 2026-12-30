"""Capture is independent of control. Only the RMUA window's upper-right crop is stored."""
from collections import deque
import json
import re
import subprocess
import threading
import time
from typing import NamedTuple

from PIL import Image

from adapters.ros_noetic.stereo_images import decode_image
from evaluation.metrics.hud_capture import decode_xwd


def window_id():
    tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, check=True,
                          timeout=3).stdout.decode(errors='replace')
    ids = re.findall(r'^\s*(0x[\da-fA-F]+) "RMUA\s*"', tree, re.M)
    if len(ids) != 1:
        raise RuntimeError('Expected one visible X11 window titled RMUA. Use render mode.')
    return ids[0]


def screenshot(window):
    # During a window transition X_GetImage can fail or return an unusable frame.
    for retries in range(4):
        start = time.monotonic()
        try:
            result = subprocess.run(['xwd', '-silent', '-id', window], capture_output=True, timeout=2)
            end = time.monotonic()
            if result.returncode:
                raise RuntimeError('xwd: '+result.stderr.decode(errors='replace').strip())
            img = decode_xwd(result.stdout)
            if img.size != (1280, 720):
                raise RuntimeError('RMUA window must be 1280x720, got %s' % (img.size,))
            return img.crop((1025, 0, 1280, 320)), start, end, retries
        except (RuntimeError, ValueError):
            if retries == 3:
                raise
            time.sleep(.06)


def camera_image(msg, side):
    frame = decode_image(msg, side, 0)
    pixels = frame.pixels
    if frame.encoding == 'mono8':
        return Image.fromarray(pixels[:, :, 0]).convert('RGB')
    # Pillow can unpack the validated ROS rows directly, including row padding.
    raw = {'bgr8': 'BGR', 'rgb8': 'RGB', 'bgra8': 'BGRX', 'rgba8': 'RGBX'}
    return Image.frombytes('RGB', (msg.width, msg.height), bytes(msg.data),
                           'raw', raw[frame.encoding], msg.step, 1)


class Preview(NamedTuple):
    arrival: float
    image: Image.Image
    stamp: float


class Capture:
    def __init__(self, run, window):
        self.run, self.window = run, window
        self.frames = {'left': deque(maxlen=5), 'right': deque(maxlen=5)}
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.received = threading.Event()
        self.pending = deque(maxlen=1)
        self.preview = None
        self.saved = None
        self.fault = None
        self.count = {'hud': 0, 'stereo': 0}

    def subscribe(self, stack, rospy):
        from sensor_msgs.msg import Image as RosImage
        for side in self.frames:
            topic = '/airsim_node/drone_1/front_' + side + '/Scene'
            sub = rospy.Subscriber(topic, RosImage, self.receive, callback_args=side,
                                   queue_size=1, buff_size=2**24)
            stack.callback(sub.unregister)
        for kind in self.count:
            (self.run/kind).mkdir()
        workers = [threading.Thread(target=self._preview, daemon=True)]
        workers.extend(threading.Thread(target=self._record, args=(kind,), daemon=True)
                       for kind in self.count)
        try:
            for worker in workers:
                worker.start()
                stack.callback(worker.join, 3)
        finally:
            stack.callback(self.stop.set)

    def receive(self, msg, side):
        arrival = time.monotonic()
        with self.lock:
            self.frames[side].append((msg.header.stamp.to_sec(), msg, arrival))
        self.received.set()

    def pair(self):
        with self.lock:
            for t, left, a in reversed(self.frames['left']):
                for u, right, b in reversed(self.frames['right']):
                    if abs(t-u) <= .005:
                        for q in self.frames.values():
                            q.clear()
                        return t, u, left, right, min(a, b)
        return None

    def _preview(self):
        try:
            while not self.stop.is_set():
                if not self.received.wait(.1):
                    continue
                self.received.clear()
                pair = self.pair()
                if pair:
                    t, u, left, right, arrival = pair
                    img = camera_image(left, 'left')
                    self.preview = Preview(arrival, img.resize((480, 360)), (t+u)/2)
                    # A slow JPEG write must not queue old frames ahead of the next save.
                    self.pending.append((t, u, img, right, arrival))
        except Exception as exc:
            self.fault = 'preview: %s' % exc

    def fresh(self, now, stamp=None):
        preview, saved = self.preview, self.saved
        if not preview or not saved or now - min(preview.arrival, saved[0]) >= .40:
            return False
        return stamp is None or all(-.05 <= stamp-t <= .40 for t in (preview.stamp, saved[1]))

    def _record(self, kind):
        try:
            with (self.run/(kind+'.jsonl')).open('x', buffering=1) as out:
                while not self.stop.is_set():
                    tick = time.monotonic()
                    name = '%s/%06d' % (kind, self.count[kind])
                    if kind == 'hud':
                        img, start, end, retries = screenshot(self.window)
                        row = dict(start=start, end=end, file=name+'.png', retries=retries)
                        img.save(self.run/row['file'])
                    else:
                        if not self.pending:
                            self.stop.wait(.01)
                            continue
                        t, u, img, right, arrival = self.pending.pop()
                        row = dict(stamp=(t+u)/2, left_stamp=t, right_stamp=u,
                                   left=name+'_l.jpg', right=name+'_r.jpg')
                        img.save(self.run/row['left'], quality=92)
                        camera_image(right, 'right').save(self.run/row['right'], quality=92)
                    print(json.dumps(row), file=out)
                    if kind == 'stereo':
                        self.saved = arrival, row['stamp']
                    self.count[kind] += 1
                    self.stop.wait(max(0., .10 - (time.monotonic() - tick)))
        except Exception as exc:
            self.fault = '%s: %s' % (kind, exc)
