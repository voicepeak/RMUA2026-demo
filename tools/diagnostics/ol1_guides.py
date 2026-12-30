"""Extract offline OL1 junction guides from candidate geometry and lane axes."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import label

from tools.diagnostics.ol1_sim import build


def enclosed_opening(front):
    """Find the largest bounded free region, ignoring sky and ground."""
    groups, count = label(np.isnan(front))
    edge = set(np.r_[groups[0], groups[-1], groups[:, 0], groups[:, -1]])
    openings = [groups == k for k in range(1, count+1) if k not in edge]
    if not openings:
        raise ValueError('no bounded opening found on the road axis')
    return max(openings, key=np.count_nonzero)


def opening_guides(road, vertices, triangles):
    from foundation.road_scene import segment_intersections

    origin = np.array(road['roots'][0])
    axis = np.array(road['enter'][0])-origin
    axis[2] = 0.
    axis /= np.linalg.norm(axis)
    basis = np.array([axis, [-axis[1], axis[0], 0.], [0., 0., 1.]])
    local = (vertices-origin) @ basis.T
    lo, hi = local[triangles].min(axis=1), local[triangles].max(axis=1)
    y, z = np.mgrid[-10:10.01:.5, -8:8.01:.5]
    front = np.full_like(y, np.nan)
    back = front.copy()
    for k in np.ndindex(y.shape):
        start = np.array([0., y[k], z[k]])
        end = np.array([65., y[k], z[k]])
        mask = np.all((lo <= end) & (hi >= start), axis=1)
        hits = end[0]*segment_intersections(start, end, local, triangles[mask])
        if hits.size:
            front[k], back[k] = hits.min(), hits.max()
    region = enclosed_opening(front)
    offsets = [y[region].mean(), z[region].mean()]
    depths = [np.nanmedian(front), np.nanmedian(back)]
    guides = np.array([[x, *offsets] for x in depths]) @ basis + origin
    return guides


def generate(sim, scene):
    surfaces = sim.candidate_map
    index, = [i for i, obj in enumerate(surfaces.placements) if 'Junction' in obj['actor']]
    rotation, translation, scale = surfaces.transforms[index]
    vertices, triangles = surfaces.meshes[surfaces.placements[index]['mesh']]
    vertices = (rotation.apply(vertices*scale)+translation)/100
    routes = sorted({leg['route'] for stage in scene['stages'] for leg in stage['legs']})
    result = {}
    for route in routes:
        guides = opening_guides(scene['routes'][str(route)], vertices, triangles)
        if surfaces.sweep_sphere_ue(*guides*100, 60.)['hits']:
            raise ValueError(f'guide chord blocked at R{route}')
        result[str(route)] = guides.tolist()
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--platform', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    simulator, _, data = build(args.platform)
    guides = generate(simulator, data)
    with args.out.open('x') as f:
        json.dump(guides, f, indent=2, allow_nan=False)
        f.write('\n')
