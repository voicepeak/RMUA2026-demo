"""Manual local simulator survey and offline score alignment."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

from .analysis import analyze


def dashboard(root, flight):
    import tkinter as tk
    from .flight import motion, ZERO

    root.title('Gate survey  /  simulator VEL')
    root.resizable(False, False)
    root.configure(bg='#101c2d')
    def label(text, color='#d3e0ef'):
        widget = tk.Label(root, text=text, fg=color, bg='#101c2d', font=('monospace', 11), pady=5)
        widget.pack()
        return widget

    status = label('Waiting for simulator ...', '#55dfbf')
    image = tk.Label(root, bg='#071220', width=480, height=360)
    image.photo = tk.PhotoImage(width=480, height=360)
    image.configure(image=image.photo)
    image.pack()
    telemetry = label('IMU + GPS')
    label('W/S forward/back   A/D left/right   Q/E yaw')
    label('Space/C up/down    Shift fine       X hold')
    label('Esc ends recording   |   keep this window focused', '#ffc979')
    keys = set()
    releases = {}
    last_preview = None
    last_tick = time.monotonic()

    def clear(_=None):
        keys.clear()
        flight.intent = (time.monotonic(), ZERO)

    def press(event):
        key = event.keysym.lower()
        if key in releases:
            root.after_cancel(releases.pop(key))
        if key == 'escape':
            clear()
            flight.stop.set()
        elif key == 'return' and flight.ready:
            flight.arm.set()
        elif flight.active:
            keys.add(key)

    def release(event):
        # X11 auto-repeat emits release/press pairs in one event batch.
        key = event.keysym.lower()
        def drop():
            releases.pop(key, None)
            keys.discard(key)
        if key not in releases:
            releases[key] = root.after_idle(drop)

    def tick():
        nonlocal last_preview, last_tick
        if flight.stop.is_set():
            root.quit()
            return
        now = time.monotonic()
        focused = root.focus_displayof() is not None
        pair = flight.capture.preview
        fresh = flight.capture.fresh(now)
        if not focused or not fresh or now-last_tick > .15:
            clear()
        last_tick = now
        flight.intent = now, ZERO if 'x' in keys else motion(keys)
        if pair and pair.arrival != last_preview:
            last_preview = pair.arrival
            ppm = b'P6\n480 360\n255\n' + pair.image.tobytes()
            image.photo = tk.PhotoImage(data=ppm, format='PPM')
            image.configure(image=image.photo)
        if not flight.ready:
            text = 'Waiting for GPS, IMU, stereo and HUD ...'
        elif not focused:
            text = 'PAUSED  /  click here for keyboard focus'
        elif not fresh:
            text = 'STALE CAMERA  /  zero velocity requested'
        elif not flight.active:
            text = 'Press ENTER to enable manual VEL'
        else:
            text = 'MANUAL   |   HUD %d   Stereo %d' % (
                flight.capture.count['hud'], flight.capture.count['stereo'])
        status.configure(text=text)
        state = flight.state
        if state:
            telemetry.configure(text='N %7.2f   E %7.2f   D %7.2f   %.2f m/s' %
                                (*state.position_ned, math.hypot(*state.velocity_ned)))
        root.after(30, tick)

    root.bind('<KeyPress>', press)
    root.bind('<KeyRelease>', release)
    root.bind('<FocusOut>', clear)
    root.protocol('WM_DELETE_WINDOW', flight.stop.set)
    root.after(0, tick)
    root.mainloop()


def fly(args):
    import tkinter as tk
    import rospy
    from airsim_ros.msg import VelCmd
    from .capture import Capture, window_id, screenshot
    from .flight import Flight

    for command in ('xwininfo', 'xwd', 'tesseract'):
        if not shutil.which(command):
            raise RuntimeError('Missing '+command)
    if 'eng' not in subprocess.check_output(['tesseract', '--list-langs'], text=True,
                                            stderr=subprocess.STDOUT).splitlines():
        raise RuntimeError('Missing tesseract-ocr-eng')
    window = window_id()
    screenshot(window)
    root = tk.Tk()
    project = Path(__file__).resolve().parents[2]
    base = project/'runs/gate_survey'
    if args.run_dir:
        run = args.run_dir.resolve()
        if run.parent != base.resolve() or any(p.name not in ('ros.log', 'simulator.log')
                                               for p in run.iterdir()):
            raise ValueError('Expected a new runs/gate_survey session')
    else:
        run = base/datetime.now().strftime('seed%d-' % args.seed + '%Y%m%d-%H%M%S-%f')
        run.mkdir(parents=True)
    print('Survey:', run, flush=True)
    version = 'unknown'
    if shutil.which('git'):
        git = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=project, text=True, capture_output=True)
        if git.returncode == 0:
            version = git.stdout.strip()
    info = dict(seed_declared=args.seed, mode='manual_sim_vel', git=version,
                window_id=window, world='NED metres', source='IMU/GPS estimate',
                timebase='host monotonic seconds, ROS simulation header seconds',
                started=datetime.now().astimezone().isoformat(), status='started')
    with (run/'session.json').open('x') as session:
        json.dump(info, session, indent=2)
    flight = Flight(Capture(run, window))
    flight.worker.start()
    try:
        dashboard(root, flight)
    except KeyboardInterrupt:
        flight.reason = 'interrupt'
    finally:
        flight.stop.set()
        root.destroy()
        flight.worker.join(timeout=8.)
        if flight.worker.is_alive():
            flight.error = 'Worker did not stop, close the simulator'
        info.update(status='error' if flight.error else flight.reason, error=flight.error,
                    commands=flight.sent, frames=flight.capture.count)
        (run/'session.json').write_text(json.dumps(info, indent=2)+'\n')
        print(info, flush=True)
    if flight.sent >= 2 and not args.no_analyze and not flight.worker.is_alive():
        analyze(run)
    if flight.error or not flight.sent:
        raise RuntimeError(flight.error or 'No commands recorded')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    capture = sub.add_parser('fly', help='local simulator only, Enter enables VEL')
    capture.add_argument('--seed', required=True, type=int, help='record the simulator launch seed')
    capture.add_argument('--run-dir', type=Path, help='fresh session from tools/gate_survey.sh')
    capture.add_argument('--no-analyze', action='store_true')
    offline = sub.add_parser('analyze', help='regenerate score_events.csv without ROS')
    offline.add_argument('run', type=Path)
    offline.add_argument('--lag-ms', type=float, default=0.)
    offline.add_argument('--reread', action='store_true', help='run OCR again')
    args = parser.parse_args()
    if args.mode == 'fly':
        if args.seed < 0:
            parser.error('invalid seed')
        fly(args)
    else:
        analyze(args.run, args.lag_ms, args.reread)


if __name__ == '__main__':
    main()
