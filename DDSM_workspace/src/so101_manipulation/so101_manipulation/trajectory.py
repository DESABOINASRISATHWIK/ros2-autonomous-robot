"""Joint-space trajectory generation (no ROS dependency).

Synchronised point-to-point motion with quintic time scaling
(zero velocity and acceleration at both ends).  The duration is the
smallest T such that every joint respects its velocity and acceleration
limit:

    quintic s(tau), tau = t/T:  max ds/dt   = 1.875 / T
                                max d2s/dt2 = 5.7735 / T^2
    => T >= 1.875 * |dq| / v_max  and  T >= sqrt(5.7735 * |dq| / a_max)
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence

import numpy as np

QUINTIC_VMAX = 1.875
QUINTIC_AMAX = 5.773502691896258  # 10/sqrt(3)


@dataclass
class TrajPoint:
    t: float
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray


def quintic_duration(q0, q1, v_max, a_max, min_duration: float = 0.5) -> float:
    dq = np.abs(np.asarray(q1, float) - np.asarray(q0, float))
    v_max = np.broadcast_to(np.asarray(v_max, float), dq.shape)
    a_max = np.broadcast_to(np.asarray(a_max, float), dq.shape)
    t_v = np.max(QUINTIC_VMAX * dq / v_max) if dq.size else 0.0
    t_a = np.max(np.sqrt(QUINTIC_AMAX * dq / a_max)) if dq.size else 0.0
    return float(max(min_duration, t_v, t_a))


def quintic_segment(q0, q1, duration: float, dt: float = 0.05, t0: float = 0.0) -> List[TrajPoint]:
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    dq = q1 - q0
    n = max(1, int(math.ceil(duration / dt)))
    pts = []
    for i in range(1, n + 1):
        tau = i / n
        s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
        sd = (30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4) / duration
        sdd = (60 * tau - 180 * tau ** 2 + 120 * tau ** 3) / duration ** 2
        pts.append(TrajPoint(t0 + tau * duration, q0 + s * dq, sd * dq, sdd * dq))
    return pts


def plan_waypoints(waypoints: Sequence[Sequence[float]], v_max, a_max,
                   dt: float = 0.05, min_segment: float = 0.5,
                   speed_scale: float = 1.0) -> List[TrajPoint]:
    """Rest-to-rest quintic segments through a list of joint waypoints.

    The first waypoint is the start state (not emitted as a point).
    speed_scale in (0, 1] slows everything down uniformly.
    """
    speed_scale = float(np.clip(speed_scale, 0.05, 1.0))
    v = np.asarray(v_max, float) * speed_scale
    a = np.asarray(a_max, float) * speed_scale ** 2
    pts: List[TrajPoint] = []
    t = 0.0
    for q0, q1 in zip(waypoints[:-1], waypoints[1:]):
        T = quintic_duration(q0, q1, v, a, min_segment)
        seg = quintic_segment(q0, q1, T, dt, t)
        pts.extend(seg)
        t += T
    return pts


def check_limits(points: Sequence[TrajPoint], lower, upper, v_max, a_max, tol: float = 1e-6) -> List[str]:
    """Return a list of human-readable violations (empty = OK)."""
    errs = []
    lower, upper = np.asarray(lower), np.asarray(upper)
    v_max, a_max = np.asarray(v_max), np.asarray(a_max)
    for p in points:
        if np.any(p.q < lower - tol) or np.any(p.q > upper + tol):
            errs.append(f't={p.t:.2f}: position limit')
        if np.any(np.abs(p.qd) > v_max * (1 + 1e-3) + tol):
            errs.append(f't={p.t:.2f}: velocity limit')
        if np.any(np.abs(p.qdd) > a_max * (1 + 1e-3) + tol):
            errs.append(f't={p.t:.2f}: acceleration limit')
    return errs
