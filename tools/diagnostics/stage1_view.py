"""Offline paired field-of-view check from recorded estimates, not visual detection."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from perception.stereo_depth.geometry import load_nominal_rig
from tools.diagnostics.follow_ol1 import ROOT, SCENE, waypoints, closest


def longest_window(times, visible, max_gap):
    """Count only spans bounded by two visible samples. Never fill missing frames."""
    duration = longest = 0.
    for dt, valid in zip(np.diff(times), visible[:-1] & visible[1:]):
        duration = duration+dt if valid and dt <= max_gap else 0.
        longest = max(duration, longest)
    return float(longest)


def horizontal_overlap(camera, body):
    """Ignore only vertical clipping. Reject points behind the optical plane."""
    x, _, z = camera.body_to_optical(body).T
    u_times_z = camera.fx*x + camera.cx*z
    return (z > 0.) & (u_times_z >= 0.) & (u_times_z < camera.width*z)


def image_check(run, start, end):
    """Sparse consistency on actual stored frames. No gate labels or range claims."""
    import cv2
    from perception.stereo_depth.epipolar import measure_sparse_epipolar
    cv2.setNumThreads(1)
    stats = []
    for line in (run/'pairs.jsonl').read_text().splitlines():
        pair = json.loads(line)
        if not start <= pair['left'] <= end:
            continue
        if abs(pair['left']-pair['right']) > .005:
            raise ValueError('unpaired frames')
        frames = [cv2.imread(str(run/('front_%05d_%s.jpg' % (pair['pair'], side))),
                             cv2.IMREAD_GRAYSCALE) for side in ('left','right')]
        if any(im is None or im.shape != (720,960) for im in frames):
            raise ValueError('invalid archived image')
        report, *_ = measure_sparse_epipolar(*frames)
        q = report['vertical_residual_inliers_p50_p95_p99_max_px']
        stats.append((report['fundamental_inliers'], report['positive_disparity_inliers'],
                      q[1] if q else None))
    if not stats:
        raise ValueError('missing stereo samples')
    residual = [v for _, _, v in stats if v is not None]
    return dict(pairs=len(stats), median_inliers=float(np.median([s[0] for s in stats])),
                median_positive_inliers=float(np.median([s[1] for s in stats])),
                pairs_without_inliers=len(stats)-len(residual),
                median_inlier_vertical_p95_px=float(np.median(residual)) if residual else None)


def analyze(run, images=False):
    summary = json.loads((run/'summary.json').read_text())
    if not summary['reached_reference_end'] or summary['short'] or summary['fault']:
        raise ValueError('full completed runs only')
    log = [json.loads(line) for line in (run/'trajectory.jsonl').read_text().splitlines()]
    xyz = np.array([x['ned'] for x in log])
    stamps = np.array([x['stamp'] for x in log])
    q = Rotation.from_quat(np.array([x['wxyz'] for x in log])[:, [1,2,3,0]])
    if not np.all(np.diff(stamps)>0) or len(log)!=summary['commands']:
        raise ValueError('invalid trajectory log')
    _, targets = waypoints(json.loads(SCENE.read_bytes()), stage=1)
    near = np.array(closest(targets, xyz))
    if not np.all(np.diff(near[:,0])>0):
        raise ValueError('waypoint order')
    rig = load_nominal_rig(ROOT/'configs/simulator_settings.json')
    def coverage(t, max_gap):
        pos = np.column_stack([np.interp(t, stamps, axis) for axis in xyz.T])
        rotations = Slerp(stamps, q)(t)
        # Select the next root along the recorded flight, not the closest in 3D.
        passage = np.interp(near[:,0], np.arange(len(stamps)), stamps)
        idx = np.searchsorted(passage, t).clip(max=len(targets)-1)
        body = rotations.inv().apply(targets[idx]-pos)
        distance = np.linalg.norm(body, axis=1)
        window = (idx>0) & (t<passage[-1]) & (distance>=8.) & (distance<=20.)
        left, _, ok_l = rig.left.project_body(body)
        right, _, ok_r = rig.right.project_body(body)
        both = ok_l & ok_r
        x = (left[:,0]+right[:,0])*.5
        horizontal = np.abs(np.degrees(np.arctan2(body[:,1], body[:,0])))
        spans, misses = [], []
        inside_x = horizontal_overlap(rig.left, body) & horizontal_overlap(rig.right, body)
        for i in range(1, len(targets)):
            selected = idx == i
            times = t[selected]
            eligible = window[selected]
            span = longest_window(times, eligible & both[selected], max_gap)
            spans.append(span)
            if span < .5:
                available = longest_window(times, eligible, max_gap)
                horizontal_s = longest_window(times, eligible & inside_x[selected], max_gap)
                misses.append(dict(point=i+1, available_s=available, horizontal_s=horizontal_s,
                                   visible_s=span))
        return dict(targets=len(spans), visible_half_second=sum(s>=.5 for s in spans),
                    projected_fraction=float(both[window].mean()),
                    central_half_fraction=float((both & (abs(x-rig.left.cx)<rig.left.width/4))[window].mean()),
                    horizontal_p95_deg=float(np.percentile(horizontal[window],95)),
                    longest_continuous_s=spans, missed_windows=misses)
    result = dict(scene=run.name, within_half_m=int(sum(near[:,1]<=.5)),
                  worst_waypoint_m=near[:,1].max(), pose_samples=coverage(stamps,.1))
    if 'stereo' in log[0]:
        pair = np.array([x['stereo'] for x in log])
        times = np.unique(pair[:,1:].mean(axis=1))
        times = times[(times>=stamps[0]) & (times<=stamps[-1])]
        result.update(observed_pairs=len(times), pair_samples=coverage(times,.15),
                      stereo_age_ms_p50_p95_max=np.percentile((stamps-pair[:,1])*1000,[50,95,100]).tolist())
    if images:
        result['sampled_images'] = image_check(run, stamps[0], stamps[-1])
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--images', action='store_true', help='also check sampled stereo JPEGs')
    args = parser.parse_args()
    print(json.dumps([analyze(run, args.images) for run in args.runs], indent=2, allow_nan=False))
