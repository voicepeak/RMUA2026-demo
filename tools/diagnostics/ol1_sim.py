"""Isolated OL1 physics and map checks. No ROS, simulator connection or score output."""
import argparse
from collections import Counter
import csv
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'docs/evidence/ol1_reconstruction_20261230/scene.json'
PLATFORM = 'dea2162bd9cb18a7c962828121f42eb1a707a548'
# Approximate alignment from platform foundation/reports/frame_alignment.md
ORIGIN_CM = np.array([.008, .001, -7.])
RADIUS_M = .25


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ue_m(ned):
    return np.asarray(ned) * [1, 1, -1] + ORIGIN_CM / 100


def ned_m(ue):
    return (np.asarray(ue) - ORIGIN_CM / 100) * [1, 1, -1]


class EnterBoxes:
    """Static TriggerEnter boxes. Report centre-point entries, independent of UE rules."""
    def __init__(self, scene, source):
        if sha(source) != scene['inputs'][source.name]:
            raise ValueError('static volume table differs from reconstruction')
        groups = {}
        for obj in json.loads(source.read_bytes())['placements']:
            if obj['component'] == 'TriggerEnter':
                groups.setdefault(obj['attachment_owners'][-1]['actor'], []).append(obj)
        self.keys, boxes = [], []
        for track in [*scene['routes'].values(), *scene['sides'].values()]:
            candidates = groups.pop(track['name'])
            for i, point in enumerate(track['enter']):
                matches = [b for b in candidates
                           if np.linalg.norm(np.array(b['translation_ue_cm']) / 100 - point) < .001]
                if len(matches) != 1:
                    raise ValueError('unmatched trigger')
                candidates.remove(matches[0])
                boxes.append(matches[0])
                self.keys.append((track['name'], i))
            if candidates:
                raise ValueError('unused trigger')
        if groups:
            raise ValueError('unused tracks')
        self.center = np.array([b['translation_ue_cm'] for b in boxes]) / 100
        self.axes = Rotation.from_quat([b['quaternion_xyzw'] for b in boxes]).inv().as_matrix()
        self.half = np.array([b['box_half_extents_cm'] for b in boxes]) * [b['scale'] for b in boxes] / 100

    def local(self, point):
        return np.einsum('ijk,ik->ij', self.axes, np.asarray(point) - self.center)

    def crossings_ned(self, start, end, *, origin_ue_cm):
        if not np.array_equal(origin_ue_cm, ORIGIN_CM):
            raise ValueError('inconsistent origin')
        # Segment versus oriented boxes. A fast step may enter and leave one box.
        a, b = self.local(ue_m(start)), self.local(ue_m(end))
        delta = b - a
        parallel = np.abs(delta) < 1e-12
        divisor = np.where(parallel, 1, delta)
        t1, t2 = (-self.half-a)/divisor, (self.half-a)/divisor
        near = np.max(np.where(parallel, -np.inf, np.minimum(t1, t2)), axis=1)
        far = np.min(np.where(parallel, np.inf, np.maximum(t1, t2)), axis=1)
        outside = np.abs(a) > self.half
        hit = (outside.any(axis=1) & ~(parallel & outside).any(axis=1)
               & (near >= 0) & (near <= 1) & (near <= far))
        return sorted((dict(track=self.keys[i][0], index=self.keys[i][1], fraction=float(near[i]))
                       for i in np.flatnonzero(hit)), key=lambda x: x['fraction'])


def build(platform):
    platform = platform.resolve()
    revision = subprocess.check_output(['git', '-C', platform, 'rev-parse', 'HEAD'], text=True).strip()
    if revision != PLATFORM:
        raise ValueError('expected rmua2026-platform ' + PLATFORM)
    sys.path.insert(0, str(platform))
    from foundation.map_scene import CandidateMap
    from foundation.quad import Params
    from foundation.sim import PhysicsSim

    data = platform / 'foundation/asset_analysis'
    scene = json.loads(SCENE.read_bytes())
    boxes = EnterBoxes(scene, data / 'OL1_road_box_volumes_candidate.json')
    surfaces = CandidateMap.load(data)
    # Fixture in foundation/tests/test_sim.py, not calibrated vehicle parameters.
    params = Params(.9, (.0046890742, .0069312, .010421166), .18, 12., .16, .01)
    sim = PhysicsSim(params, candidate_map=surfaces, map_origin_ue_cm=ORIGIN_CM,
                     drone_radius_m=RADIUS_M, gate_volumes=boxes)
    return sim, params, scene


def physics_check(sim, params, road):
    hover = params.mass * params.gravity / (4 * params.max_thrust)
    pwm = [hover] * 4
    position = ned_m(road['enter'][32])
    trials = {}
    for case, velocity in [('along', [5, 0, 0]), ('sideways', [0, 5, 0])]:
        sim.reset(dict(position=position, velocity=velocity, rotor_signal=pwm))
        entries = []
        for _ in range(60):
            state, info = sim.step(pwm, .05)
            entries.extend(info['gate_events'])
            if info['terminal']:
                break
        trials[case] = dict(initial_velocity=velocity, elapsed_s=info['sim_time'],
                            final_ned_m=state['position'].tolist(), collision=info['collision'],
                            entries=entries, ambiguous=info['ambiguous_gate_events'])
    return dict(params=asdict(params), pwm=pwm, initial_ned_m=position.tolist(), trials=trials)


def surface_checks(sim, scene):
    surfaces = sim.candidate_map
    results = {}
    for track in [*scene['routes'].values(), *scene['sides'].values()]:
        # Straight chords are geometric probes, not a proposed flight path.
        points = np.asarray(track['roots']) * 100
        touched = []
        for i, (a, b) in enumerate(zip(points, points[1:])):
            hits = surfaces.sweep_sphere_ue(a, b, RADIUS_M*100)['hits']
            if hits:
                touched.append(dict(start_index=i, actors=[h['actor'] for h in hits]))
        results[track['name']] = dict(chords=len(points)-1, touched=touched)
    return results


def replay(path, sim, road):
    session = json.loads((path / 'session.json').read_bytes())
    if session['seed_declared'] != 123 or session['mode'] != 'manual_sim_vel':
        raise ValueError(f'unexpected replay input {path}')
    frames = [json.loads(row) for row in (path / 'trajectory.jsonl').read_text().splitlines()]
    first_hits = {}
    entry_stamps = {}
    skipped = 0
    for prev, cur in zip(frames, frames[1:]):
        dt = cur['stamp'] - prev['stamp']
        if (prev['epoch'] != cur['epoch'] or prev['health'] != 'OK' or cur['health'] != 'OK'
                or not 0 < dt < .2):
            skipped += 1
            continue
        result = sim.candidate_map.sweep_sphere_ned(prev['ned'], cur['ned'], RADIUS_M,
                                                    origin_ue_cm=ORIGIN_CM)
        # Continue replay after initial support contact, preserving each mesh's first hit.
        for hit in result['hits']:
            if hit['mesh'] not in first_hits:
                first_hits[hit['mesh']] = dict(hit=hit, position_ned_m=cur['ned'],
                                               seconds_before_last_command=frames[-1]['stamp']-cur['stamp'])
        for entry in sim.gate_volumes.crossings_ned(prev['ned'], cur['ned'], origin_ue_cm=ORIGIN_CM):
            if entry['track'] == road['name']:
                entry_stamps.setdefault(entry['index'], prev['stamp'] + dt*entry['fraction'])
    with (path / 'score_events.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    observations = []
    for row in rows:
        if row['status'] != 'candidate' or int(row['after']) != int(row['before'])+1:
            continue
        # Hypothesis only: +1 corresponds to the next R1 queue index.
        before = int(row['before'])
        if not 0 <= before < len(road['pending_queue']):
            continue
        index = road['pending_queue'][before]
        point = ue_m([float(row[k]) for k in ('north_m', 'east_m', 'down_m')])
        j = sim.gate_volumes.keys.index((road['name'], index))
        axis = sim.gate_volumes.axes[j, 0]
        root = np.array(road['roots'][index])
        local = sim.gate_volumes.local(point)[j]
        lag = (float(row['sim_est_s'])-entry_stamps[index]) if index in entry_stamps else None
        observations.append(dict(index=index, hud_minus_first_entry_sim_s=lag, window_ms=float(row['window_ms']),
                                 root_plane_m=float((point-root) @ axis),
                                 center_plane_m=float(local[0]),
                                 near_face_m=float(local[0]+sim.gate_volumes.half[j, 0]),
                                 inside_box=bool(np.all(np.abs(local) <= sim.gate_volumes.half[j]))))
    return dict(run=path.name, session_error=session.get('error'),
                collision_end_disabled=session.get('collision_end_disabled'),
                statuses=Counter(r['status'] for r in rows), observations=observations,
                first_hit_per_mesh=first_hits, skipped_intervals=skipped,
                entered_indices=list(entry_stamps),
                inputs={f: sha(path/f) for f in ('session.json','trajectory.jsonl','score_events.csv')})


def summarize(runs):
    data = [obs for run in runs for obs in run['observations']]
    if not data:
        return {}
    summary = dict(events=len(data), inside=sum(r['inside_box'] for r in data),
                   distinct_indices=len({r['index'] for r in data}))
    for key in ('root_plane_m', 'near_face_m', 'center_plane_m'):
        values = np.abs([r[key] for r in data])
        summary[key] = dict(median=float(np.median(values)), p95=float(np.percentile(values, 95)),
                            maximum=float(values.max()))
    lags = [r['hud_minus_first_entry_sim_s'] for r in data if r['hud_minus_first_entry_sim_s'] is not None]
    if lags:
        summary.update(matched_first_entries=len(lags), median_hud_minus_entry_sim_s=float(np.median(lags)))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--platform', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--replay', type=Path, nargs='+', default=[])
    args = parser.parse_args()
    sim, params, scene = build(args.platform)
    road = scene['routes']['1']
    trials = physics_check(sim, params, road)
    surfaces = surface_checks(sim, scene)
    runs = [replay(p, sim, road) for p in args.replay]
    report = dict(status='offline diagnostic, partial static surfaces, no official score',
                  platform=PLATFORM, script_sha256=sha(Path(__file__)), scene_sha256=sha(SCENE),
                  origin_ue_cm=ORIGIN_CM.tolist(), radius_m=RADIUS_M,
                  meshes=Counter(o['mesh'] for o in sim.candidate_map.placements),
                  excluded_building_components=sim.candidate_map.excluded_count,
                  physics=trials, surface_tests=surfaces, replay=runs, summary=summarize(runs))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('x') as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write('\n')
    print('Physics', trials['trials'])
    print('Chords', sum(v['chords'] for v in surfaces.values()),
          'with candidate contact', sum(len(v['touched']) for v in surfaces.values()))
    print('HUD comparison', report['summary'])


if __name__ == '__main__':
    main()
