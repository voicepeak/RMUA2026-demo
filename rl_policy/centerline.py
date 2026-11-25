"""Project a world NED position onto the native policy's reference waypoints."""
import numpy as np
import yaml


class Centerline:
    def __init__(self, waypoints):
        points = np.asarray(waypoints, dtype=float)
        if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 2
                or not np.isfinite(points).all()):
            raise ValueError("centerline requires at least two finite NED waypoints")
        edges = np.diff(points, axis=0)
        lengths = np.linalg.norm(edges, axis=1)
        valid = lengths > 0.
        if not valid.any():
            raise ValueError("centerline has no nonzero segments")
        self.points = points[:-1][valid]
        self.edges = edges[valid]
        self.lengths = lengths[valid]
        self.stations = np.r_[0., np.cumsum(self.lengths[:-1])]
        self.end = points[-1]

    @classmethod
    def from_yaml(cls, path):
        try:
            data = yaml.safe_load(path.read_text())
        except yaml.YAMLError as error:
            raise ValueError(f"invalid centerline YAML: {path}") from error
        if not isinstance(data, dict) or "waypoints" not in data:
            raise ValueError("centerline YAML requires a waypoints list")
        return cls(data["waypoints"])

    def project(self, position_ned):
        delta = np.asarray(position_ned) - self.points
        fraction = np.clip(np.einsum("ij,ij->i", delta, self.edges) / self.lengths**2, 0., 1.)
        offsets = fraction[:, None] * self.edges - delta
        nearest = int(np.argmin(np.einsum("ij,ij->i", offsets, offsets)))
        length = self.lengths[nearest]
        return (offsets[nearest], self.edges[nearest] / length,
                float(self.stations[nearest] + fraction[nearest] * length))


class CenterlineCourse:
    """Follow the native deployment's route order through shared endpoints."""

    def __init__(self, segments):
        self.segments = tuple(segments)
        if not self.segments:
            raise ValueError("at least one centerline is required")
        for current, following in zip(self.segments, self.segments[1:]):
            if np.linalg.norm(current.end - following.points[0]) > 3.:
                raise ValueError("successive centerlines must share a junction")
        self.index = 0
        self.station_offset = 0.

    def project(self, position_ned):
        segment = self.segments[self.index]
        if self.index + 1 < len(self.segments) and np.linalg.norm(position_ned - segment.end) < 3.:
            self.station_offset += float(segment.lengths.sum())
            self.index += 1
            segment = self.segments[self.index]
        offset, direction, station = segment.project(position_ned)
        return offset, direction, self.station_offset + station
