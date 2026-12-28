"""Offline HUD-to-trajectory alignment, using a single host monotonic clock."""
import bisect
import csv
import json
import math
import os
import re
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess

from PIL import Image
from evaluation.metrics.hud_readout import parse_text


def ocr(image):
    # Same crop and bright text mask as the repository's 1280x720 HUD readout.
    with Image.open(image) as src:
        bw = src.resize((510, 640)).crop((110, 20, 510, 550)).convert('L').point(
            lambda v: 0 if v > 230 else 255)
    pgm = b'P5\n400 530\n255\n' + bw.tobytes()
    result = subprocess.run(['tesseract', 'stdin', 'stdout', '-l', 'eng', '--psm', '6'],
                            input=pgm, capture_output=True, timeout=10,
                            env=dict(os.environ, OMP_THREAD_LIMIT='1'))
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors='replace'))
    raw = result.stdout.decode(errors='replace')
    # A lone zero is often read as capital O. Retain both the text and correction.
    normalized = re.sub(r'^(\s*Score\s*:\s*)[Oo]\s*$', r'\g<1>0', raw, flags=re.M)
    return dict(parse_text(normalized), raw=raw, corrected_zero=normalized != raw)


def read_rows(path):
    with path.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.strip()]


def crossings(frames):
    """Only accept a +1 boundary with readable, stable frames on both sides."""
    readable = [(i, f) for i, f in enumerate(frames) if f['score'] is not None]
    for (i, a), (j, b) in zip(readable, readable[1:]):
        old, new = a['score'], b['score']
        if old == new:
            continue
        if new != old + 1:
            flag = 'jump_or_reset'
        elif (j != i+1 or b['end'] - a['start'] > .30
              or b.get('retries', 0)):
            flag = 'hud_gap'
        elif (i == 0 or j+1 >= len(frames) or frames[i-1]['score'] != old
              or frames[j+1]['score'] != new or a['end']-frames[i-1]['start'] > .30
              or frames[j+1]['end']-b['start'] > .30):
            flag = 'unstable'
        elif a.get('state') and b.get('state') and a['state'] != b['state']:
            flag = 'state_change'
        else:
            flag = 'candidate'
        yield a, b, flag


def position_at(rows, times, t):
    j = bisect.bisect_left(times, t)
    if j == 0 or j == len(rows):
        return None
    a, b = rows[j-1:j+1]
    dt = times[j]-times[j-1]
    if (not 0 < dt <= .10 or a['epoch'] != b['epoch']
            or not 0 < b['stamp'] - a['stamp'] <= .10
            or a['health'] != 'OK' or b['health'] != 'OK'):
        return None
    ratio = (t-times[j-1])/dt
    def lerp(x, y):
        return x + ratio*(y-x)
    return [lerp(a['stamp'], b['stamp'])] + [lerp(x, y) for x, y in zip(a['ned'], b['ned'])]


def analyze(run, lag_ms=0., reread=False):
    run = Path(run)
    if not math.isfinite(lag_ms) or lag_ms < 0:
        raise ValueError('lag-ms must be finite and nonnegative')
    frames = read_rows(run/'hud.jsonl')
    samples = []
    for row in read_rows(run/'trajectory.jsonl'):
        # A slow simulation may publish several commands from one IMU sample.
        if samples and (row['host'], row['stamp'], row['epoch']) == (
                samples[-1]['host'], samples[-1]['stamp'], samples[-1]['epoch']):
            continue
        samples.append(row)
    times = [s['host'] for s in samples]
    if not frames or len(times) < 2:
        raise ValueError('Missing HUD or trajectory samples')
    if (not all(math.isfinite(t) for t in times)
            or any(b <= a for a, b in zip(times, times[1:]))
            or any(not 0 <= f['start'] <= f['end'] for f in frames)
            or any(b['start'] < a['end'] for a, b in zip(frames, frames[1:]))):
        raise ValueError('Non-monotonic capture times')
    cache = run/'ocr.jsonl'
    if not reread and cache.exists():
        cached = read_rows(cache)
        if [f['file'] for f in cached] != [f['file'] for f in frames]:
            raise ValueError('Frame list changed. Use --reread')
        for f, row in zip(frames, cached):
            f.update(row)
    else:
        print('OCR: %d HUD frames' % len(frames), flush=True)
        with ThreadPoolExecutor(max_workers=2) as pool, (run/'ocr.tmp').open('w') as out:
            for f, row in zip(frames, pool.map(lambda x: ocr(run/x['file']), frames)):
                f.update(row)
                print(json.dumps(dict(row, file=f['file'])), file=out)
        (run/'ocr.tmp').replace(cache)
    stereo = read_rows(run/'stereo.jsonl') if (run/'stereo.jsonl').exists() else []
    counts = dict(hud_frames=len(frames), readable=sum(f['score'] is not None for f in frames),
                  trajectory_samples=len(times), stereo_pairs=len(stereo), lag_ms=lag_ms,
                  candidates=0, review=0)
    with (run/'score_events.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['before', 'after', 'status', 'hud_before', 'hud_after', 'window_ms',
                         'lag_ms', 'host_est_s', 'sim_est_s', 'north_m', 'east_m', 'down_m',
                         'left', 'right', 'image_dt_ms'])
        for a, b, flag in crossings(frames):
            # Change is somewhere between these captures. No assumed display latency.
            t = (a['start'] + b['end']) / 2 - lag_ms/1000.
            pos = position_at(samples, times, t) if flag == 'candidate' else None
            if flag == 'candidate' and pos is None:
                flag = 'pose_gap'
            images = ['', '', '']
            if pos and stereo:
                pair = min(stereo, key=lambda p: abs(p['stamp'] - pos[0]))
                delta = pair['stamp'] - pos[0]
                if abs(delta) <= .20:
                    images = [pair['left'], pair['right'], round(1000*delta, 2)]
            counts['candidates' if pos else 'review'] += 1
            writer.writerow([a['score'], b['score'], flag, a['file'], b['file'],
                             round((b['end']-a['start'])*1000, 2), lag_ms, t]
                            + (pos or ['']*4) + images)
    (run/'analysis.json').write_text(json.dumps(counts, indent=2)+'\n')
    print(run/'score_events.csv', counts)
    if not counts['readable']:
        raise ValueError('No readable Score. Check hud/ crops, window resolution and OCR.')
    return counts
