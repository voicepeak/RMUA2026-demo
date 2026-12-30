"""Manual local simulator survey and offline score alignment."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import shutil
import socket
import subprocess
import time

from .analysis import analyze


def dashboard(root, flight):
    import tkinter as tk
    from .flight import HIGH_SPEED_HORIZONTAL, motion, ZERO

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
    if flight.high_speed:
        label('High-speed VEL  /  horizontal %.0f m/s' % HIGH_SPEED_HORIZONTAL, '#ffc979')
    if flight.monitor_flight_limits:
        label('Flight limits  /  recording only', '#ffc979')
        label('Vertical %.0f m/s  /  Brake on release' % flight.vertical_speed, '#ffc979')
    label('W/S forward/back   A/D left/right   Q/E yaw')
    label('Space/C up/down    Shift fine       X ' + ('brake' if flight.monitor_flight_limits else 'hold'))
    label('Esc ends recording   |   keep this window focused', '#ffc979')
    keys = set()
    releases = {}
    enter_held = False
    last_preview = None
    last_tick = time.monotonic()

    def clear(_=None):
        keys.clear()
        flight.intent = (time.monotonic(), ZERO)

    def update_intent(now, focused, fresh):
        if not flight.active or not focused or not fresh or now-last_tick > .15:
            clear()
            return
        values = ZERO if 'x' in keys else motion(
            keys, high_speed=flight.high_speed, vertical_speed=flight.vertical_speed,
        )
        flight.intent = (now, values)

    def key_changed():
        if flight.monitor_flight_limits:
            now = time.monotonic()
            update_intent(now, root.focus_displayof() is not None, flight.capture.fresh(now))

    def press(event):
        nonlocal enter_held
        key = event.keysym.lower()
        if key in releases:
            root.after_cancel(releases.pop(key))
        if key == 'escape':
            clear()
            flight.stop.set()
        elif key == 'return':
            if not enter_held and flight.ready and not flight.active:
                clear()
                flight.arm.set()
            enter_held = True
        elif flight.active:
            keys.add(key)
            key_changed()

    def release(event):
        # X11 auto-repeat emits release/press pairs in one event batch.
        key = event.keysym.lower()
        def drop():
            nonlocal enter_held
            releases.pop(key, None)
            keys.discard(key)
            if key == 'return':
                enter_held = False
            key_changed()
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
        update_intent(now, focused, fresh)
        last_tick = now
        if pair and pair.arrival != last_preview:
            last_preview = pair.arrival
            ppm = b'P6\n480 360\n255\n' + pair.image.tobytes()
            image.photo = tk.PhotoImage(data=ppm, format='PPM')
            image.configure(image=image.photo)
        if flight.pause_reason:
            text = 'Paused: '+flight.pause_reason
            if flight.ready and focused and fresh:
                text += ' / Press ENTER to resume'
        elif not flight.ready:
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
    from .flight import (
        BASE_OVERSPEED, HIGH_SPEED_HORIZONTAL, HIGH_SPEED_OVERSPEED, Flight,
    )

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
        if run.parent != base.resolve() or any(p.name not in ('ros.log', 'simulator.log', 'game_config.json')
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
    config_path = run/'game_config.json'
    game_config = json.loads(config_path.read_text()) if config_path.is_file() else {}
    collision_end_disabled = game_config.get('IgnoreAllHitCollision')
    flight = Flight(Capture(run, window), high_speed=args.high_speed,
                    monitor_flight_limits=args.monitor_flight_limits,
                    pause_on_sensor_loss=args.monitor_flight_limits and collision_end_disabled is True)
    info = dict(seed_declared=args.seed, mode='manual_sim_vel', git=version,
                high_speed=args.high_speed,
                flight_limits_enforced=not args.monitor_flight_limits,
                collision_end_disabled=collision_end_disabled,
                horizontal_command_max_m_s=HIGH_SPEED_HORIZONTAL if args.high_speed else 1.,
                vertical_command_max_m_s=flight.vertical_speed,
                brake_on_idle=args.monitor_flight_limits,
                overspeed_m_s=HIGH_SPEED_OVERSPEED if args.high_speed else BASE_OVERSPEED,
                overspeed_scope='horizontal' if args.high_speed else 'total',
                vel_acceleration=flight.acceleration,
                window_id=window, world='NED metres', source='IMU/GPS estimate',
                timebase='host monotonic seconds, ROS simulation header seconds',
                started=datetime.now().astimezone().isoformat(), status='started')
    with (run/'session.json').open('x') as session:
        json.dump(info, session, indent=2)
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
        if flight.limit_event:
            info['flight_limit'] = flight.limit_event
        if flight.observed_flight_limits:
            info['observed_flight_limits'] = flight.observed_flight_limits
        if flight.sensor_pauses:
            info['sensor_pauses'] = flight.sensor_pauses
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
    capture.add_argument('--high-speed', action='store_true', help='enable the 20 m/s horizontal simulator profile')
    capture.add_argument('--monitor-flight-limits', action='store_true',
                         help='record flight-limit events without ending an isolated high-speed simulator session')
    offline = sub.add_parser('analyze', help='regenerate score_events.csv without ROS')
    offline.add_argument('run', type=Path)
    offline.add_argument('--lag-ms', type=float, default=0.)
    offline.add_argument('--reread', action='store_true', help='run OCR again')
    args = parser.parse_args()
    if args.mode == 'fly':
        if args.seed < 0:
            parser.error('invalid seed')
        if args.monitor_flight_limits and (
                not args.high_speed or args.run_dir is None
                or any(name != 'lo' for _, name in socket.if_nameindex())):
            parser.error('--monitor-flight-limits requires a dedicated high-speed simulator in a loopback-only container')
        fly(args)
    else:
        analyze(args.run, args.lag_ms, args.reread)


if __name__ == '__main__':
    main()
