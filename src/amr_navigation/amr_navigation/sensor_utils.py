import math
import numpy as np

from .robot_config import US_MOUNTS, US_MIN_RANGE, US_MAX_RANGE


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max,
                   geo, max_use=6.0):
    """LaserScan -> Nx2 array of obstacle points in base_link."""
    r = np.asarray(ranges, dtype=float)
    if r.size == 0:
        return np.zeros((0, 2))
    ang = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r >= max(range_min, 1e-3)) & (r <= min(range_max, max_use))
    r = r[ok]
    ang = ang[ok]
    return np.column_stack((geo.lidar_x + r * np.cos(ang),
                            geo.lidar_y + r * np.sin(ang)))


def us_to_points(us):
    """dict name -> range (or None) -> Nx2 obstacle points in base_link."""
    pts = []
    for name, r in us.items():
        if r is None or name not in US_MOUNTS:
            continue
        if not (US_MIN_RANGE <= r < US_MAX_RANGE - 0.02):
            continue
        mx, my, myaw = US_MOUNTS[name]
        pts.append((mx + r * math.cos(myaw), my + r * math.sin(myaw)))
    if not pts:
        return np.zeros((0, 2))
    return np.array(pts)


def _us_min(us, names):
    vals = [us.get(n) for n in names]
    vals = [v for v in vals if v is not None and US_MIN_RANGE <= v < US_MAX_RANGE - 0.02]
    return min(vals) if vals else math.inf


def front_us_min(us):
    return _us_min(us, ('front_left', 'front_right'))


def rear_us_min(us):
    return _us_min(us, ('rear_left', 'rear_right'))


def forward_clearance(points, geo, extra=0.0):
    """Free distance between the front edge of the robot and the nearest obstacle
    inside the robot's forward swept corridor."""
    if points.shape[0] == 0:
        return math.inf
    m = (points[:, 0] > 0.0) & (np.abs(points[:, 1]) < geo.half_width + extra)
    if not m.any():
        return math.inf
    return max(float(points[m, 0].min()) - geo.front, 0.0)


def rear_clearance(points, geo, extra=0.05):
    if points.shape[0] == 0:
        return math.inf
    m = (points[:, 0] < 0.0) & (np.abs(points[:, 1]) < geo.half_width + extra)
    if not m.any():
        return math.inf
    return max(float((-points[m, 0]).min()) - geo.rear, 0.0)


def side_clearances(points, geo):
    """(left, right) clearance between chassis side and nearest obstacle beside it."""
    if points.shape[0] == 0:
        return math.inf, math.inf
    m = (points[:, 0] > -geo.rear) & (points[:, 0] < geo.front)
    p = points[m]
    left = right = math.inf
    if p.shape[0]:
        l = p[p[:, 1] > 0.0, 1]
        r = -p[p[:, 1] < 0.0, 1]
        if l.size:
            left = max(float(l.min()) - geo.half_width, 0.0)
        if r.size:
            right = max(float(r.min()) - geo.half_width, 0.0)
    return left, right
