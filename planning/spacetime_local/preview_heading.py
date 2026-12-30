"""Horizontal camera lookahead on a time-sampled NED path, in radians."""
import numpy as np


class PreviewHeading:
    def __init__(self, plan, lookahead_m=14.):
        # Keep the target ahead along the curve even when crossing a waypoint.
        t = plan.rows[:, 0]
        p = plan.rows[:, 1:4]
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        if not np.isfinite(lookahead_m) or lookahead_m <= 0 or s[-1] < lookahead_m:
            raise ValueError('insufficient lookahead')
        # On the braking tail, hold the final approach direction instead of
        # computing a bearing to a vanishing displacement.
        start = np.minimum(s, s[-1]-lookahead_m)
        xy = np.column_stack([np.interp(start+lookahead_m, s, axis)-np.interp(start, s, axis)
                              for axis in p[:, :2].T])
        if np.min(np.linalg.norm(xy, axis=1)) < .3*lookahead_m:
            raise ValueError('ambiguous preview direction')
        yaw = np.unwrap(np.arctan2(xy[:, 1], xy[:, 0]))
        grid = np.linspace(0., t[-1], int(np.ceil(t[-1]/.01))+1)
        # Symmetric smoothing is offline, with no runtime sensor lookahead.
        window = np.hanning(101)
        yaw = np.convolve(np.pad(np.interp(grid, t, yaw), 50, mode='edge'),
                          window/window.sum(), mode='valid')
        rate = np.gradient(yaw, grid)
        rate[[0, -1]] = 0.
        if abs(yaw[0]) > .1 or np.max(abs(rate)) > .45:
            raise ValueError('preview exceeds heading envelope')
        self.grid, self.yaw, self.rate = grid, yaw, rate

    def sample(self, t):
        if not np.isfinite(t) or t < 0:
            raise ValueError('invalid preview time')
        return float(np.interp(t, self.grid, self.yaw)), float(np.interp(t, self.grid, self.rate))
