"""Build offline OL1 geometry from two independent captures and pinned static tables."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SURVEY = ROOT / 'docs/evidence/ol1_routes_20261229'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def xyz(vector):
    return [vector[k] / 100 for k in 'XYZ']


def world_knots(spline):
    """Control points and arrive/leave tangents in UE world metres."""
    rot = spline['rotation']
    if rot['Roll'] or rot['Pitch']:
        raise ValueError('expected yaw-only spline transform')
    theta = math.radians(rot['Yaw'])
    c, s = math.cos(theta), math.sin(theta)

    def rotate(vec):
        x, y, z = xyz(vec)
        return [c*x - s*y, s*x + c*y, z]

    knots = []
    for i, point in enumerate(spline['points']):
        if point['in'] != i:
            raise ValueError('expected unit-spaced spline keys')
        pos = [a+b for a, b in zip(rotate(point['pos']), xyz(spline['location']))]
        knots.append(dict(p=pos, arrive=rotate(point['arrive']), leave=rotate(point['leave'])))
    return knots


def hermite(a, b, t):
    return [(1-t)**2 * ((1+2*t)*x + t*u) + t*t * ((3-2*t)*y + (t-1)*v)
            for x, u, y, v in zip(a['p'], a['leave'], b['p'], b['arrive'])]


def measure(knots, points):
    # A coarse global search per span followed by local refinement. No fit to roots.
    spans = list(zip(knots, knots[1:]))
    samples = [[hermite(a, b, j/256) for j in range(257)] for a, b in spans]
    length = sum(math.dist(a, b) for pts in samples for a, b in zip(pts, pts[1:]))

    def nearest(point, i):
        # Refine both sides of a shared knot, even when its coarse sample wins.
        j = min(range(257), key=lambda j: math.dist(point, samples[i][j]))
        lo, hi = max(0, j-1)/256, min(256, j+1)/256

        def error(t):
            return math.dist(point, hermite(*spans[i], t))

        for _ in range(42):
            left, right = (2*lo+hi)/3, (lo+2*hi)/3
            if error(left) < error(right):
                hi = right
            else:
                lo = left
        return error((lo+hi)/2), i + (lo+hi)/2

    errors, keys = zip(*(min(nearest(point, i) for i in range(len(spans))) for point in points))
    if any(x <= y for x, y in zip(keys, keys[1:])):
        raise ValueError('root indices do not run from hub to outer endpoint')
    return length, errors


def enter_center(gate):
    x, y, z, w = gate['quaternion_xyzw']
    axis = [1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)]
    return [u/100 + 10*v for u, v in zip(gate['position_cm'], axis)]


def match(gates, boxes):
    """Check one-to-one spatial agreement within each named spline."""
    if len(gates) != len(boxes):
        raise ValueError('different actor counts')
    centers = [enter_center(g) for g in gates]
    error, used, arrows = [], set(), {}
    for i, center in enumerate(centers):
        delta, j = min((math.dist(center, metres(box)), j) for j, box in enumerate(boxes))
        if j in used or delta > .001:
            raise ValueError(f'ambiguous or unmatched TriggerEnter at index {i} ({delta} m)')
        used.add(j)
        error.append(delta)
        for suffix in ('ArrowIn', 'ArrowOut'):
            if boxes[j]['actor'].endswith(suffix):
                arrows[suffix] = i
    return centers, error, arrows


def metres(box):
    return [a/100 for a in box['translation_ue_cm']]


def captures(dirs):
    files = [d / 'routes.json' for d in dirs]
    first, second = [json.loads(p.read_bytes()) for p in files]
    if first['run_id'] == second['run_id'] or any(r['seed'] != 123 or r['state'] != 'Pending1'
                                                for r in (first, second)):
        raise ValueError('need independent Pending1 seed 123 captures')
    if dict(first, run_id=None) != dict(second, run_id=None):
        raise ValueError('captures differ')
    old = json.loads((SURVEY / 'verification.json').read_bytes())
    for key in ('map', 'version', 'settings_sha256', 'rules_sha256', 'exe_sha256', 'pak_sha256', 'control'):
        if old['config'][key] != first[key]:
            raise ValueError('survey mismatch ' + key)
    if sha(SURVEY / 'roots.csv') != old['roots_sha256']:
        raise ValueError('historical CSV changed')
    with (SURVEY / 'roots.csv').open() as stream:
        archive = [list(map(float, row)) for row in list(csv.reader(stream))[1:]]
    actual = [[r['route_index'], g['index'], *g['position_cm'], *g['quaternion_xyzw'], *g['scale']]
              for r in first['routes'] for g in r['gates']]
    if archive != actual:
        raise ValueError('main roots differ from previous survey')
    return first, {p.parent.name: sha(p) for p in files}


def reconstruct(args):
    run, evidence = captures(args.runs)
    files = [args.re / 'artifacts/maps/maps_summary_all.json',
             ROOT / 'configs/official_rules_baseline.json']
    files.extend(args.platform / f'foundation/asset_analysis/OL1_{key}_volumes_candidate.json'
                 for key in ('road_box', 'factory', 'port'))
    maps, rules, roads, factories, ports = [json.loads(f.read_bytes()) for f in files]
    config = maps['RMUA2024OL1']['config']
    boxes = {}
    for item in roads['placements']:
        if item['component'] == 'TriggerEnter':
            boxes.setdefault(item['attachment_owners'][-1]['actor'], []).append(item)
    static = {x['RouteIndex']: x['spline'] for x in config['RouteConfigs']}
    side_names = {x['SideTrackIndex']: x['SideTrack']['name'] for x in config['SideTrackConfigs']}
    factory = {x['actor']: x for x in factories['placements']}
    port = {x['actor']: x for x in ports['placements']}
    routes, sides, errors, offsets = {}, {}, [], []
    for group in run['routes'] + run['side_tracks']:
        main = 'route_index' in group
        number = group['route_index' if main else 'side_index']
        name = static[number]['actor'] if main else side_names[number]
        gates = group['gates']
        if [g['index'] for g in gates] != list(range(group['count'])):
            raise ValueError('indices must be contiguous')
        centers, distances, arrows = match(gates, boxes.pop(name))
        offsets.extend(distances)
        roots = [[v/100 for v in g['position_cm']] for g in gates]
        item = dict(name=name, roots=roots, enter=centers)
        if main:
            knots = world_knots(static[number])
            length, residual = measure(knots, roots)
            errors.extend(residual)
            f = factory[name + '_Factory']
            item.update(knots=knots, length_m=round(length, 3), max_error_m=max(residual),
                        factory=metres(f), port=metres(port[name + '_Port']), arrows=arrows,
                        factory_half_m=[v/100 for v in f['box_half_extents_cm']],
                        factory_xyzw=f['quaternion_xyzw'], pending_queue=group['pending_queue'])
            routes[number] = item
        else:
            item.update(side_index=number, quaternion_xyzw=[g['quaternion_xyzw'] for g in gates],
                        scale=[g['scale'] for g in gates])
            sides[name] = item
    if boxes or len(routes) != 12 or len(sides) != 24:
        raise ValueError('incomplete spline coverage')
    if len(errors) != 363 or len(offsets) != 471:
        raise ValueError('unexpected OL1 inventory or spline mismatch')
    if any(routes[i]['pending_queue'] for i in routes if i not in (1, 3)):
        raise ValueError('additional active queues')
    order = rules['engineering_constraints']['route']
    # Factory obligations from docs/archive/refactor_design_v1.0.md, rule p9.
    stages = []
    for stage, (a, b) in enumerate(zip(order, order[1:]), 1):
        inbound, outbound = routes[a], routes[b]
        required = [] if stage < 4 else [a] if stage == 4 else [a, b]
        gap = [r['knots'][-1]['p'] for r in (inbound, outbound)]
        legs = []
        for number, sign in ((a, -1), (b, 1)):
            route = routes[number]
            sequence = list(range(len(route['roots'])))[::sign]
            if stage == 1 and sequence != route['pending_queue']:
                raise ValueError('first stage conflicts with observed queue')
            branches = []
            if number in required:
                for tag in (['I', 'O'] if sign == -1 else ['O', 'I']):
                    side = sides[route['name'] + '_' + tag]
                    # Infer geometric direction only. Side arrays do not share one orientation.
                    points = side['enter']
                    toward = math.dist(points[0], route['factory']) > math.dist(points[-1], route['factory'])
                    indices = list(range(len(points)))
                    expect_toward = len(branches) == 0
                    if toward != expect_toward:
                        indices.reverse()
                    branches.append(dict(name=side['name'], indices=indices))
            legs.append(dict(route=number, main_indices=sequence, inspection_branches=branches))
        stages.append(dict(stage=stage, legs=legs, factory_routes=required, hub_gap=gap,
                           hub_chord_m=round(math.dist(*gap), 3),
                           main_splines_m=round(inbound['length_m'] + outbound['length_m'], 3)))
    return dict(frame='UE world metres, Z up, xyzw', status='offline geometry only, not a flight path',
                seed=run['seed'], version=run['version'], state=run['state'], map=run['map'],
                notes=['enter = root + 10 m along local X, checked against static TriggerEnter',
                       'main_indices describe geometry only, not an active scoring queue',
                       'hub_gap endpoints are disconnected, inspection legs inferred, interiors unknown'],
                captures=evidence, probe_sha256=run['probe_sha256'],
                inputs={f.name: sha(f) for f in files + [SURVEY / 'roots.csv']},
                checks=dict(main_count=len(errors), side_count=len(offsets)-len(errors),
                            max_root_curve_m=max(errors), max_enter_error_m=max(offsets)),
                routes=routes, sides=sides, stages=stages)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--re', type=Path, required=True)
    p.add_argument('--platform', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('runs', nargs=2, type=Path)
    args = p.parse_args()
    scene = reconstruct(args)
    args.out.mkdir(parents=True, exist_ok=False)
    data = json.dumps(scene, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    (args.out / 'scene.json').write_text(data + '\n')
    viewer = Path(__file__).with_name('ol1_viewer.html').read_text()
    (args.out / 'index.html').write_text(viewer.replace('/*SCENE*/null', data.replace('</', '<\\/')))
    print(scene['checks'])


if __name__ == '__main__':
    main()
