"""Compare OL1 snapshots by (RouteIndex, component index) and export offline evidence."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def indexed(groups):
    points = {}
    seen = set()
    for group in groups:
        road = group['route_index']
        gates = group['gates']
        if road in seen or not gates or sorted(g['index'] for g in gates) != list(range(group['count'])):
            raise ValueError(f'duplicate road or missing/duplicate index on road{road}')
        seen.add(road)
        for gate in gates:
            points[road, gate['index']] = gate
    return points


def compare(reference, observed):
    if reference.keys() != observed.keys():
        raise ValueError(f'missing {reference.keys()-observed.keys()}, extra {observed.keys()-reference.keys()}')
    maxima = dict(position_cm=0., rotation_deg=0., scale=0.)
    for key, a in reference.items():
        b = observed[key]
        for name in ('position_cm', 'scale'):
            distance = math.dist(a[name], b[name])
            if not math.isfinite(distance):
                raise ValueError(f'nonfinite {name} at {key}')
            maxima[name] = max(maxima[name], distance)
        q, r = a['quaternion_xyzw'], b['quaternion_xyzw']
        if any(len(v) != 4 or not math.isclose(math.hypot(*v), 1., abs_tol=1e-4) for v in (q, r)):
            raise ValueError(f'invalid quaternion at {key}')
        # q and -q describe the same orientation. Use chord lengths near zero.
        q, r = [[x / math.hypot(*v) for x in v] for v in (q, r)]
        chords = math.dist(q, r), math.dist(q, [-x for x in r])
        angle = math.degrees(4 * math.atan2(min(chords), max(chords)))
        maxima['rotation_deg'] = max(maxima['rotation_deg'], angle)
    return dict(matched=len(reference), missing=0, extra=0, duplicates=0, max_error=maxima)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audit', type=Path, required=True, help='platform data/audits/ol1_seed123')
    parser.add_argument('--splines', type=Path, required=True, help='RE artifacts/tables/routes.csv')
    parser.add_argument('--out', type=Path, required=True, help='new evidence directory')
    parser.add_argument('runs', nargs='+', type=Path, help='individual run directories, seed 123 first')
    args = parser.parse_args()
    runs = [json.loads((d / 'routes.json').read_bytes()) for d in args.runs]
    first = runs[0]
    if first['seed'] != 123 or sum(r['seed'] == 123 for r in runs) < 2:
        parser.error('need two seed 123 captures, including the first')
    if len({r['run_id'] for r in runs}) != len(runs):
        parser.error('repeated run ID')
    ref = indexed(first['routes'])
    if len({tuple(g['position_cm']) for g in ref.values()}) != len(ref):
        raise ValueError('duplicate positions')
    fixed = ('version', 'map', 'state', 'score', 'control', 'frame', 'exe_sha256',
             'pak_sha256', 'settings_sha256', 'rules_sha256', 'probe_sha256', 'stop', 'exit_code')
    config = {k: first[k] for k in fixed}
    report = dict(config=config, runs=[], status=first['status'], count=len(ref),
                  unique_positions=len(ref), routes=[], splines_sha256=digest(args.splines))
    for d, run in zip(args.runs, runs):
        if any(run[k] != config[k] for k in fixed) or run['state'] != 'Pending1':
            raise ValueError(f'config mismatch in {d}')
        if sorted(g['route_index'] for g in run['routes']) != list(range(1, 13)):
            raise ValueError(f'incomplete route inventory in {d}')
        result = compare(ref, indexed(run['routes']))
        if run['routes'] != first['routes']:
            raise ValueError(f'route records differ in {d}: {result}')
        report['runs'].append(dict(directory=d.name, seed=run['seed'],
                                   sha256=digest(d / 'routes.json'), **result))
    old = []
    sources = {}
    for road in (1, 3):
        file = args.audit / f'road{road}_components.json'
        sources[file.name] = digest(file)
        old.append(dict(json.loads(file.read_bytes()), route_index=road))
    history = compare(indexed(old), {k: v for k, v in ref.items() if k[0] in (1, 3)})
    report['historical'] = dict(source_sha256=sources, **history)
    with args.splines.open() as stream:
        static = [r for r in csv.DictReader(stream) if r['map'] == 'RMUA2024OL1']
    for group in first['routes']:
        road = group['route_index']
        line = sorted((r for r in static if int(r['route_index']) == road), key=lambda r: int(r['point']))
        start = [float(line[0]['world_' + axis]) for axis in 'xyz']
        positions = [g['position_cm'] for g in group['gates']]
        gaps = [math.dist(a, b) for a, b in zip(positions, positions[1:])]
        report['routes'].append(dict(route_index=road, spline=line[0]['spline'], count=len(positions),
                                     pending_queue=group['pending_queue'],
                                     last_to_spline_start_cm=math.dist(positions[-1], start),
                                     min_gap_cm=min(gaps), max_gap_cm=max(gaps)))
    args.out.mkdir(parents=True, exist_ok=False)
    table = args.out / 'roots.csv'
    with table.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow('route_index,index,x_cm,y_cm,z_cm,qx,qy,qz,qw,scale_x,scale_y,scale_z'.split(','))
        for key, gate in sorted(ref.items()):
            writer.writerow([*key, *gate['position_cm'], *gate['quaternion_xyzw'], *gate['scale']])
    report['roots_sha256'] = digest(table)
    (args.out / 'verification.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(len(runs), 'identical snapshots;', len(ref), 'roots; historical comparison:', history)


if __name__ == '__main__':
    main()
