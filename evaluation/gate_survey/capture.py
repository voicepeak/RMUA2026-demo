"""Capture is independent of control. Only the RMUA window's upper-right crop is stored."""
from collections import deque
import json
import re
import subprocess
import threading
import time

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
    # Mapping or moving the controller window can transiently invalidate X_GetImage.
    for retries in range(4):
        start = time.monotonic()
        result = subprocess.run(['xwd', '-silent', '-id', window], capture_output=True, timeout=2)
        end = time.monotonic()
        if not result.returncode:
            break
        time.sleep(.06)
    else:
        raise RuntimeError('xwd: '+result.stderr.decode(errors='replace').strip())
    img = decode_xwd(result.stdout)
    if img.size != (1280, 720):
        raise RuntimeError('RMUA window must be 1280x720, got %s' % (img.size,))
    return img.crop((1025, 0, 1280, 320)), start, end, retries


def camera_image(msg, side):
    frame = decode_image(msg, side, 0)
    pixels = frame.pixels
    if frame.encoding == 'mono8':
        return Image.fromarray(pixels[:, :, 0]).convert('RGB')
    rgb = pixels[:, :, :3]
    if frame.encoding.startswith('bgr'):
        rgb = rgb[:, :, ::-1]
    return Image.fromarray(rgb)


class Capture:
    def __init__(self, run, window):
        self.run, self.window = run, window
        self.frames = {'left': deque(maxlen=5), 'right': deque(maxlen=5)}
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.preview = None
        self.image_stamp = 0.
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
            worker = threading.Thread(target=self._record, args=(kind,), daemon=True)
            worker.start()
            stack.callback(worker.join, 3)
        stack.callback(self.stop.set)

    def receive(self, msg, side):
        with self.lock:
            self.frames[side].append((msg.header.stamp.to_sec(), msg))

    def pair(self):
        with self.lock:
            for t, left in reversed(self.frames['left']):
                for u, right in reversed(self.frames['right']):
                    if abs(t-u) <= .005:
                        for q in self.frames.values():
                            q.clear()
                        return t, u, left, right
        return None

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
                        pair = self.pair()
                        if not pair:
                            self.stop.wait(.01)
                            continue
                        t, u, left, right = pair
                        row = dict(stamp=(t+u)/2, left_stamp=t, right_stamp=u,
                                   left=name+'_l.jpg', right=name+'_r.jpg')
                        img = camera_image(left, 'left')
                        img.save(self.run/row['left'], quality=92)
                        camera_image(right, 'right').save(self.run/row['right'], quality=92)
                        self.image_stamp = row['stamp']
                        self.preview = tick, img.resize((480, 360))
                    print(json.dumps(row), file=out)
                    self.count[kind] += 1
                    self.stop.wait(max(0., .10 - (time.monotonic() - tick)))
        except Exception as exc:
            self.fault = '%s: %s' % (kind, exc)
