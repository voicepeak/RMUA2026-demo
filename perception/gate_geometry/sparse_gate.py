"""Triangulate the painted inner gate rails directly from rectified stereo."""
from dataclasses import dataclass
from itertools import combinations

import numpy as np

from perception.gate_geometry.stereo_gate import _vertical_edges


@dataclass(frozen=True)
class SparseGate:
    center_body: tuple
    normal_body: tuple
    width_m: float
    height_m: float


def sparse_gate_candidates(left, right, rig):
    import cv2

    if (left.pixels.shape[:2] != (rig.left.height, rig.left.width)
            or right.pixels.shape != left.pixels.shape
            or left.metadata.stamp != right.metadata.stamp):
        return ()
    left_edges = _vertical_edges(left.pixels, left.encoding, cv2, join_gaps=True)
    right_edges = _vertical_edges(right.pixels, right.encoding, cv2, join_gaps=True)
    matches = []
    for x, top, bottom, _ in left_edges:
        height = bottom - top
        options = []
        for rx, rt, rb, _ in right_edges:
            if not 5. <= x - rx <= 125:
                continue
            error = abs(top - rt) + abs(bottom - rb)
            if error <= max(7.0, 0.13 * height):
                options.append((error, rx))
        options.sort()
        if not options or (len(options) > 1 and options[1][0] - options[0][0] < 4):
            continue
        pixel = np.array(((x, top), (x, bottom)))
        right_pixel = pixel.copy()
        right_pixel[:, 0] = options[0][1]
        xyz, valid, _ = rig.triangulate_body(pixel, right_pixel, max_depth_m=50.)
        if valid.all():
            matches.append((x, top, bottom, options[0][1], xyz))

    gates = []
    for a, b in combinations(matches, 2):
        ax, at, ab, ar, lhs = a
        bx, bt, bb, br, rhs = b
        lh, rh = ab - at, bb - bt
        left_disparity, right_disparity = ax - ar, bx - br
        if (bx - ax < 1.1 * max(lh, rh) or min(lh, rh) < .7 * max(lh, rh)
                or abs((at + ab) - (bt + bb)) > .35 * max(lh, rh)
                or not ar < br or abs(left_disparity - right_disparity) > max(2, .18 * left_disparity)):
            continue
        disparity = .5 * (left_disparity + right_disparity)
        if disparity < 10 and abs(left_disparity - right_disparity) <= 1.:
            # A one-pixel difference at long range can be rail quantization.
            pixels = np.array(((ax, at), (ax, ab), (bx, bt), (bx, bb)))
            right_pixels = pixels - (disparity, 0.)
            xyz, valid, _ = rig.triangulate_body(pixels, right_pixels, max_depth_m=50.)
            if not valid.all():
                continue
            lhs, rhs = xyz[:2], xyz[2:]
        horizontal = rhs.mean(axis=0) - lhs.mean(axis=0)
        vertical = .5 * (lhs[1] - lhs[0] + rhs[1] - rhs[0])
        width = float(np.linalg.norm(horizontal))
        height = float(np.linalg.norm(vertical))
        if not (6 <= width <= 11 and 2.5 <= height <= 5.5):
            continue
        center = .5 * (lhs.mean(axis=0) + rhs.mean(axis=0))
        normal = np.cross(horizontal, vertical)
        normal /= np.linalg.norm(normal)
        if normal @ center < 0:
            normal = -normal
        gates.append(SparseGate(tuple(center), tuple(normal), width, height))
    return tuple(sorted(gates, key=lambda gate: gate.center_body[0]))
