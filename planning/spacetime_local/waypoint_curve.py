"""Offline interpolating reference. No map, simulator or controller dependency."""
import math

import numpy as np
from scipy.interpolate import CubicSpline


class WaypointCurve:
    """Natural cubic in chord distance, with smooth acceleration to/from cruise."""
    def __init__(self, points, cruise=5., ramp_accel=.8, buffer_m=2.):
        p = np.asarray(points, dtype=float)
        if p.ndim != 2 or p.shape[1] != 3 or len(p) < 2 or not np.isfinite(p).all():
            raise ValueError('need at least two finite 3D points')
        if not all(math.isfinite(x) and x > 0 for x in (cruise, ramp_accel, buffer_m)):
            raise ValueError('positive speed, acceleration and buffer required')
        delta = np.diff(p, axis=0)
        distance = np.linalg.norm(delta, axis=1)
        if np.any(distance < 1e-6):
            raise ValueError('coincident adjacent waypoints')
        self.stations = buffer_m + np.r_[0., np.cumsum(distance)]
        self.length_parameter = self.stations[-1] + buffer_m
        before = p[0] - buffer_m * delta[0] / distance[0]
        after = p[-1] + buffer_m * delta[-1] / distance[-1]
        self.path = CubicSpline(np.r_[0., self.stations, self.length_parameter],
                                np.vstack([before, p, after]), bc_type='natural')
        # v/vmax = 3u^2 - 2u^3. Each ramp consumes 0.5 * vmax * ramp_time.
        self.speed = min(cruise, math.sqrt(self.length_parameter * ramp_accel / 1.5))
        self.ramp = 1.5 * self.speed / ramp_accel
        self.duration = self.length_parameter / self.speed + self.ramp

    def sample(self, times):
        """Vectorized NED position, velocity and acceleration. Hold outside the profile."""
        t = np.clip(np.asarray(times, dtype=float), 0., self.duration)
        remaining = self.duration - t
        u = np.minimum(np.minimum(t, remaining)/self.ramp, 1.)
        ramp_distance = self.speed * self.ramp * (u**3 - .5*u**4)
        s = np.where(t < self.ramp, ramp_distance, self.speed*(t-.5*self.ramp))
        s = np.where(remaining < self.ramp, self.length_parameter-ramp_distance, s)
        ds = self.speed * u**2 * (3-2*u)
        dds = self.speed * 6*u*(1-u)/self.ramp * np.sign(remaining-t)
        tangent = self.path(s, 1)
        return (self.path(s), tangent*ds[..., None],
                self.path(s, 2)*ds[..., None]**2 + tangent*dds[..., None])
