"""Offline OL1 inventory. Only read the simulator child launched in this container."""
import hashlib
import json
import math
import os
import signal
from pathlib import Path
import struct
import subprocess
import sys
import time
import uuid

GAME = Path('/sim/Build/LinuxNoEditor/RMUA')
BINARY = GAME / 'Binaries/Linux/RMUA-Linux-Shipping'
CONTENT = GAME / 'Content'
OUT = Path('/out')
EXE_HASH = '5231addfa25ddaa9e4473ea9ac40c9c0bc685174e69cd14bb49159f443b97800'
PAK_HASH = '2407662b224ed28c64412402af044da85aced07d78ce6fc0948e6be11ea2a0c2'


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def snapshot(read, seed):
    # Layout for this Linux shipping build only. Never persist process addresses.
    def pointer(addr):
        value, = read(addr, 'Q')
        if not 0x10000 <= value < 2**47 or value % 8:
            raise ValueError('invalid pointer')
        return value

    def array(addr, limit):
        data, size, capacity = read(addr, 'Qii')
        if not 0 <= size <= capacity <= limit or (size and not data):
            raise ValueError('invalid array size or storage')
        return data, size

    config = pointer(0x719F540)
    if read(pointer(0x71A1C18) + 0x19C, 'i') != (seed,):
        raise ValueError('seed mismatch')
    text, length = array(config + 0x308, 128)
    state = read(text, f'{2*length}s')[0].decode('utf-16-le').rstrip('\0')
    if state != 'Pending1' or read(config + 0x2FC, 'i') != (0,):
        raise ValueError(f'waiting for Pending1 and zero score, saw {state!r}')
    table, size = array(config + 0x250, 32)
    if size != 12:
        raise ValueError(f'incomplete route table ({size})')
    groups = {}
    roots = set()

    def components(spline, label):
        items, count = array(spline + 0x240, 256)
        queue, n = array(spline + 0x2D0, 256)
        order = list(read(queue, f'{n}i')) if n else []
        if not count or (order and sorted(order) != list(range(count))):
            raise ValueError(f'{label} incomplete')
        gates = []
        for index in range(count):
            actor = pointer(items + 8 * index)
            root = pointer(actor + 0x130)
            if root in roots:
                raise ValueError('duplicate root')
            roots.add(root)
            values = read(root + 0x1C0, '4f3f4x3f')
            quat, xyz, scale = values[:4], values[4:7], values[7:]
            if (not all(map(math.isfinite, values)) or abs(math.hypot(*quat)-1) > 1e-4
                    or min(scale) <= 0 or not any(xyz)):
                raise ValueError(f'invalid transform {label}[{index}]')
            gates.append(dict(index=index, position_cm=xyz, quaternion_xyzw=quat, scale=scale))
        return order, gates

    for row in range(size):
        route, spline, interval = read(table + 24 * row, 'i4xQi')
        if route not in range(1, 13) or route in groups or interval != 2100:
            raise ValueError('unexpected route table')
        if not spline or read(spline + 0x230, 'i') != (route,):
            raise ValueError('spline index mismatch')
        order, gates = components(spline, f'road{route}')
        groups[route] = dict(route_index=route, segment_interval=interval, count=len(gates),
                             pending_queue=order, gates=gates)
    if {i for i, g in groups.items() if g['pending_queue']} != {1, 3}:
        raise ValueError('unexpected initial queues')

    # SideTrackConfigs has its own 1-based IDs and no SegmentInterval field.
    table, size = array(config + 0x290, 32)
    if size != 24:
        raise ValueError('incomplete side track table')
    sides = {}
    for row in range(size):
        key, spline = read(table + 16 * row, 'i4xQ')
        if key not in range(1, 25) or key in sides or not spline:
            raise ValueError('unexpected side track table')
        order, gates = components(spline, f'side{key}')
        sides[key] = dict(side_index=key, count=len(gates), pending_queue=order, gates=gates)
    return [groups[i] for i in sorted(groups)], [sides[i] for i in sorted(sides)]


def collect(child, seed):
    deadline = time.monotonic() + 55
    previous = None
    last_error = None
    with open(f'/proc/{child.pid}/mem', 'rb', buffering=0) as mem:
        def read(addr, fmt):
            layout = struct.Struct('<' + fmt)
            return layout.unpack(os.pread(mem.fileno(), layout.size, addr))

        while time.monotonic() < deadline:
            time.sleep(.5)
            if child.poll() is not None:
                raise RuntimeError(f'simulator exited {child.returncode}')
            try:
                routes = snapshot(read, seed)
            except (ValueError, OSError, OverflowError, struct.error) as exc:
                previous = None
                if str(exc) != last_error:
                    last_error = str(exc)
                    print(last_error, flush=True)
                continue
            if routes == previous:
                return routes
            previous = routes
    raise TimeoutError('no stable OL1 snapshot')


def main(seed):
    if not Path('/.dockerenv').exists() or not 0 <= seed < 2**31:
        raise SystemExit('use the isolated launcher and a nonnegative int32 seed')
    rules = CONTENT / 'Configs/GameConfig.json'
    if json.loads(rules.read_bytes()) != dict(IgnoreAllHitCollision=False, IgnoreOverTime=False):
        raise SystemExit('expected stock rules')
    paks = list((CONTENT / 'Paks').glob('*.pak'))
    if sha(BINARY) != EXE_HASH or len(paks) != 1 or sha(paks[0]) != PAK_HASH:
        raise SystemExit('unknown simulator build or map pack')
    command = [str(BINARY), 'RMUA', 'seed', str(seed), '-nullrhi', '-settings=/settings.json']
    log = OUT / 'simulator.log'
    with log.open('xb') as stream:
        child = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT)
        try:
            routes, sides = collect(child, seed)
        finally:
            # End only our own disposable child. UE teardown after TERM crashed
            # in this build, and INT left it running. Reject any earlier exit.
            child.kill()
            child.wait()
    if child.returncode != -signal.SIGKILL:
        raise RuntimeError(f'unexpected exit {child.returncode}, see {log}')
    loads = [line.split('LogLoad: LoadMap: ')[1].split('?')[0].strip()
             for line in log.read_text(errors='replace').splitlines() if 'LogLoad: LoadMap: ' in line]
    if not loads or loads[-1] != '/Game/Maps/RMUA2024OL/RMUA2024OL1':
        raise RuntimeError(f'unconfirmed map {loads}')
    record = dict(stop='collector SIGKILL after stable snapshot', exit_code=child.returncode, run_id=str(uuid.uuid4()), version='12.0.0.5', map=loads[-1], seed=seed,
                  state='Pending1', score=0, control='none', command=command,
                  status='offline candidate roots only; aperture and scoring unverified',
                  frame='UE world cm, quaternion xyzw', exe_sha256=EXE_HASH, pak_sha256=PAK_HASH,
                  settings_sha256=sha(Path('/settings.json')), rules_sha256=sha(rules),
                  probe_sha256=sha(Path(__file__)), routes=routes, side_tracks=sides)
    with (OUT / 'routes.json').open('x') as target:
        json.dump(record, target, allow_nan=False)
    print('side counts', [g['count'] for g in sides])
    print('seed', seed, 'root counts', [g['count'] for g in routes])


if __name__ == '__main__':
    main(int(sys.argv[1]))
