"""Offline arc-length timing for an existing interpolating waypoint curve."""
import math

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import BSpline, CubicSpline


class CurveTiming:
    """Bound speed by curvature and propagate braking limits in both directions.

    The discrete envelope is a planning estimate. Check the smoothed reference
    and the actual response separately before using a profile.
    """

    def __init__(self, curve, cruise, accel=1.35, spacing=.1, smooth_s=.4, *, vertical_limit=None, drag_per_m=0.):
        if not all(math.isfinite(v) and v > 0 for v in (cruise, accel, spacing, smooth_s)):
            raise ValueError('positive timing parameters required')
        self.path, self.stations = curve.path, curve.stations
        count = max(3, math.ceil(curve.length_parameter/spacing)+1)
        # Avoid ill-conditioned inverse interpolation near coincident grid nodes.
        u = np.linspace(0, curve.length_parameter, count)
        tangent = self.path(u, 1)
        scale = np.linalg.norm(tangent, axis=1)
        if scale.min() < 1e-5:
            raise ValueError('singular curve tangent')
        arc = cumulative_trapezoid(scale, u, initial=0.)
        self.parameter = CubicSpline(arc, u)
        curvature = np.linalg.norm(np.cross(tangent, self.path(u, 2)), axis=1)/scale**3
        # Reserve some tangential authority even at the curvature limit.
        v2 = np.minimum(cruise**2, .94*accel/np.maximum(curvature, 1e-12))
        if vertical_limit is not None:
            if not math.isfinite(vertical_limit) or vertical_limit <= 0:
                raise ValueError("invalid vertical speed limit")
            slope = np.abs(tangent[:, 2])/scale
            v2 = np.minimum(v2, (vertical_limit/np.maximum(slope, 1e-9))**2)
        if not math.isfinite(drag_per_m) or drag_per_m < 0:
            raise ValueError("invalid drag coefficient")
        if drag_per_m:
            # Quadratic drag consumes part of the thrust budget even at cruise.
            v2 = np.minimum(v2, .97*accel/np.hypot(curvature, drag_per_m))
        v2[[0, -1]] = 0.
        # For each interval budget the normal component at the larger curvature
        # and the maximum reachable speed. Propagate braking limits in reverse.
        ds = np.diff(arc)
        bend = np.maximum(curvature[1:], curvature[:-1])
        for direction in (1, -1):
            w = v2[::direction]
            for i, (length, k) in enumerate(zip(ds[::direction], bend[::direction])):
                normal = k*(w[i] + 2*accel*length)
                tangential = math.sqrt(max(0., accel**2-normal**2))
                if drag_per_m and direction == 1:
                    # Do not credit drag as extra braking authority.
                    tangential = max(0., tangential-drag_per_m*(w[i]+2*accel*length))
                w[i+1] = min(w[i+1], w[i] + 2*tangential*length)
        v = np.sqrt(np.maximum(0., v2))
        if np.any(v[1:]+v[:-1] <= 0.):
            raise ValueError('unreachable interval at this spacing')
        dt = 2*ds/(v[1:]+v[:-1])
        times = np.r_[0., np.cumsum(dt)]
        # Sample the piecewise constant-acceleration profile at uniform times.
        # Three repeated controls on each end give zero velocity and acceleration.
        n = max(2, math.ceil(times[-1]/smooth_s))
        grid = np.linspace(0., times[-1], n+1)
        i = np.searchsorted(times, grid[1:-1], side='right')-1
        elapsed = grid[1:-1]-times[i]
        a = np.diff(v)/dt
        distance = arc[i] + elapsed*(v[i] + .5*a[i]*elapsed)
        coeff = np.r_[np.zeros(3), distance, np.full(3, arc[-1])]
        knots = (np.arange(len(coeff)+4)-3)*grid[1]
        self.distance = BSpline(knots, coeff, 3, extrapolate=False)
        self.duration = knots[-4]

    def sample(self, times):
        t = np.clip(np.asarray(times, dtype=float), 0., self.duration)
        arc = self.distance(t)
        u = self.parameter(arc)
        du = self.parameter(arc, 1)*self.distance(t, 1)
        ddu = self.parameter(arc, 2)*self.distance(t, 1)**2 + self.parameter(arc, 1)*self.distance(t, 2)
        tangent = self.path(u, 1)
        return (self.path(u), tangent*du[..., None],
                self.path(u, 2)*du[..., None]**2 + tangent*ddu[..., None])
