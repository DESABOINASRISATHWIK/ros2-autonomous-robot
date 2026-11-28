"""LiDAR face measurement used for docking (pure numpy)."""
import math

import numpy as np


def front_face(ranges, angle_min, angle_increment, range_min, range_max,
               half_angle=math.radians(10), fit_half_angle=math.radians(20)):
    """Distance to the planar surface straight ahead and its angle.

    Returns (distance, phi): distance along the sensor x axis (robust 20th
    percentile of r*cos(a) inside +-half_angle) and phi, the robot heading
    relative to the surface normal (fit x = c + tan(phi) * y over
    +-fit_half_angle). Rotating the robot by -phi squares it up.
    (None, 0.0) if nothing valid is in front.
    """
    r = np.asarray(ranges, float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    sel = ok & (np.abs(a) <= half_angle)
    if sel.sum() < 3:
        return None, 0.0
    dist = float(np.percentile(r[sel] * np.cos(a[sel]), 20))
    wide = ok & (np.abs(a) <= max(half_angle, fit_half_angle)) & (r * np.cos(a) < dist + 0.3)
    phi = 0.0
    if wide.sum() >= 6:
        x, y = r[wide] * np.cos(a[wide]), r[wide] * np.sin(a[wide])
        phi = math.atan(np.polyfit(y, x, 1)[0])
    return dist, phi


def simulate_wall_scan(distance, phi, n=381, angle_min=-1.65, angle_max=1.65, noise=0.0, rng=None):
    """Synthetic scan of an infinite wall at perpendicular distance `distance`
    whose normal is rotated by phi relative to the robot heading (for tests)."""
    rng = rng or np.random.default_rng(0)
    a = np.linspace(angle_min, angle_max, n)
    # wall: points p with n.p = distance, n = (cos(-phi), sin(-phi)) in the robot frame
    nx, ny = math.cos(-phi), math.sin(-phi)
    denom = nx * np.cos(a) + ny * np.sin(a)
    with np.errstate(divide='ignore'):
        r = np.where(denom > 1e-6, distance / denom, np.inf)
    r = r + noise * rng.standard_normal(n)
    return r, angle_min, (angle_max - angle_min) / (n - 1)
