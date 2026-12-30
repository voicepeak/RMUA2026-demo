"""Time-indexed NED references shared by offline and bounded PWM diagnostics."""
import math

import numpy as np


class SampledReference:
    """Rows contain simulation seconds followed by position, velocity, acceleration."""

    def __init__(self, rows):
        data = np.array(rows, dtype=float, copy=True)
        if data.ndim != 2 or data.shape[1] != 10 or len(data) < 2 or not np.isfinite(data).all():
            raise ValueError('invalid reference rows')
        gaps = np.diff(data[:, 0])
        if data[0, 0] != 0 or gaps.min() <= 0 or gaps.max() > .021:
            raise ValueError('invalid reference timebase')
        if np.max(abs(data[[0, -1], 4:])) > 1e-6:
            raise ValueError('reference endpoints must be at rest')
        data.flags.writeable = False
        self.rows = data
        self.duration = float(data[-1, 0])

    def sample(self, elapsed):
        if not math.isfinite(elapsed) or elapsed < 0:
            raise ValueError('invalid elapsed time')
        t = min(elapsed, self.duration)
        i = max(1, self.rows[:, 0].searchsorted(t))
        a, b = self.rows[i-1:i+1]
        values = a[1:] + (b[1:]-a[1:])*((t-a[0])/(b[0]-a[0]))
        return values[:3], values[3:6], values[6:]


def bounded_round_trip(rows):
    """Only accept a small relative out-and-back probe, never a race trajectory."""
    plan = SampledReference(rows)
    p, v, a = (plan.rows[:, k:k+3] for k in (1, 4, 7))
    if (abs(plan.duration-13.) > 1e-6 or np.linalg.norm(p[0]) > 1e-6
            or np.linalg.norm(p[-1]-[0., 0., -1.]) > 1e-6
            or np.linalg.norm(p, axis=1).max() > 1.35
            or np.linalg.norm(p[:, :2], axis=1).max() > .81
            or p[:, 2].min() < -1.06 or p[:, 2].max() > 1e-6
            or np.linalg.norm(v, axis=1).max() > .65
            or np.linalg.norm(a, axis=1).max() > .7):
        raise ValueError('outside PWM probe envelope')
    dt = np.diff(plan.rows[:, 0])[:, None]
    for position, derivative in ((p, v), (v, a)):
        residual = np.diff(position, axis=0)/dt - (derivative[1:]+derivative[:-1])*.5
        if np.max(abs(residual)) > .001:
            raise ValueError('inconsistent probe derivatives')
    return plan
