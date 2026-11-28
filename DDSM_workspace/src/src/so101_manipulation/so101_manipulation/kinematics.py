"""URDF-driven kinematics for the SO-101 arm (no ROS dependency).

All geometry (joint origins, axes, limits) is read from the URDF at runtime,
so nothing here hard-codes link lengths.  The same code works for the
standalone arm and for the arm mounted on the mobile base, as long as you
pass the right ``base_link`` / ``tip_link`` names.

Provides
--------
* ``KinematicChain.fk(q)``              -> 4x4 pose of tip in base frame
* ``KinematicChain.link_poses(q)``      -> poses of every joint frame (for collision checks)
* ``KinematicChain.jacobian(q)``        -> 6xN geometric Jacobian (base frame)
* ``KinematicChain.manipulability(q)``  -> Yoshikawa measure (position part)
* ``KinematicChain.ik(...)``            -> damped-least-squares IK with joint
  limits, multiple seeds and an optional approach-axis constraint.

The SO-101 has 5 arm DOF, so a full 6-D pose is generally *not* reachable.
The IK therefore solves position (3) + approach direction (2) = 5 constraints,
which is the natural task for a 5-DOF wrist-pitch/roll arm.  Wrist roll is
then chosen separately (e.g. to align the jaws with the object).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']


# --------------------------------------------------------------------------
# Small SE(3) helpers
# --------------------------------------------------------------------------
def rpy_to_matrix(r: float, p: float, y: float) -> np.ndarray:
    """URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    sp = -R[2, 0]
    sp = max(-1.0, min(1.0, sp))
    p = math.asin(sp)
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock
        r = 0.0
        y = math.atan2(-R[0, 1], R[1, 1])
    return r, p, y


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=float)
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return np.eye(3)
    x, y, z = axis / n
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def make_tf(R: np.ndarray = None, t: Sequence[float] = (0, 0, 0)) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = t
    return T


def quat_from_matrix(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Return (x, y, z, w)."""
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def matrix_from_quat(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


# --------------------------------------------------------------------------
# URDF parsing
# --------------------------------------------------------------------------
@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray            # 4x4 parent->joint frame at q = 0
    axis: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0]))
    lower: float = -math.pi
    upper: float = math.pi
    velocity: float = 1.0
    effort: float = 1.0

    @property
    def movable(self) -> bool:
        return self.type in ('revolute', 'continuous', 'prismatic')

    def local_tf(self, q: float) -> np.ndarray:
        if self.type in ('revolute', 'continuous'):
            return self.origin @ make_tf(axis_angle(self.axis, q))
        if self.type == 'prismatic':
            return self.origin @ make_tf(None, self.axis * q)
        return self.origin


def _floats(text: Optional[str], default=(0.0, 0.0, 0.0)) -> List[float]:
    if text is None:
        return list(default)
    return [float(v) for v in text.split()]


def parse_urdf_joints(urdf_xml: str) -> Dict[str, Joint]:
    root = ET.fromstring(urdf_xml)
    joints: Dict[str, Joint] = {}
    for j in root.findall('joint'):
        origin = j.find('origin')
        xyz = _floats(origin.get('xyz') if origin is not None else None)
        rpy = _floats(origin.get('rpy') if origin is not None else None)
        axis_el = j.find('axis')
        axis = np.array(_floats(axis_el.get('xyz') if axis_el is not None else None,
                                (1.0, 0.0, 0.0)))
        if np.linalg.norm(axis) < 1e-12:
            axis = np.array([0.0, 0.0, 1.0])
        lim = j.find('limit')
        jt = Joint(
            name=j.get('name'), type=j.get('type'),
            parent=j.find('parent').get('link'), child=j.find('child').get('link'),
            origin=make_tf(rpy_to_matrix(*rpy), xyz), axis=axis / np.linalg.norm(axis),
        )
        if lim is not None:
            jt.lower = float(lim.get('lower', -math.pi))
            jt.upper = float(lim.get('upper', math.pi))
            jt.velocity = float(lim.get('velocity', 1.0))
            jt.effort = float(lim.get('effort', 1.0))
        if jt.type == 'continuous':
            jt.lower, jt.upper = -math.pi, math.pi
        joints[jt.name] = jt
    return joints


# --------------------------------------------------------------------------
# Chain
# --------------------------------------------------------------------------
@dataclass
class IKResult:
    success: bool
    q: np.ndarray
    position_error: float
    angle_error: float
    iterations: int
    message: str = ''


class KinematicChain:
    def __init__(self, urdf_xml: str, base_link: str = 'arm_base_link',
                 tip_link: str = 'gripper_frame_link'):
        self.all_joints = parse_urdf_joints(urdf_xml)
        self.base_link = base_link
        self.tip_link = tip_link
        by_child = {j.child: j for j in self.all_joints.values()}
        chain: List[Joint] = []
        link = tip_link
        while link != base_link:
            if link not in by_child:
                raise ValueError(f'No path from {base_link!r} to {tip_link!r} (stuck at {link!r})')
            j = by_child[link]
            chain.append(j)
            link = j.parent
        self.chain = list(reversed(chain))
        self.movable = [j for j in self.chain if j.movable]
        self.joint_names = [j.name for j in self.movable]
        self.lower = np.array([j.lower for j in self.movable])
        self.upper = np.array([j.upper for j in self.movable])
        self.vel_limits = np.array([j.velocity for j in self.movable])

    @classmethod
    def from_file(cls, path: str, **kw) -> 'KinematicChain':
        with open(path, 'r') as f:
            return cls(f.read(), **kw)

    @property
    def dof(self) -> int:
        return len(self.movable)

    # ---------------- forward kinematics ----------------
    def _walk(self, q: Sequence[float]):
        q = np.asarray(q, dtype=float)
        if q.shape != (self.dof,):
            raise ValueError(f'expected {self.dof} joint values, got {q.shape}')
        T = np.eye(4)
        k = 0
        frames = []  # (joint, T_world_jointframe_before_rotation)
        for j in self.chain:
            if j.movable:
                Tj = T @ j.origin            # joint frame before motion
                frames.append((j, Tj))
                T = T @ j.local_tf(q[k])     # = Tj @ motion(q)
                k += 1
            else:
                T = T @ j.origin
        return T, frames

    def fk(self, q: Sequence[float]) -> np.ndarray:
        return self._walk(q)[0]

    def link_poses(self, q: Sequence[float]) -> List[np.ndarray]:
        """Base pose followed by the frame of every joint (incl. fixed) and the tip."""
        q = np.asarray(q, dtype=float)
        poses = [np.eye(4)]
        T = np.eye(4)
        k = 0
        for j in self.chain:
            if j.movable:
                T = T @ j.local_tf(q[k])
                k += 1
            else:
                T = T @ j.origin
            poses.append(T.copy())
        return poses

    def jacobian(self, q: Sequence[float]) -> np.ndarray:
        """Geometric Jacobian [v; w] of the tip origin, expressed in base frame."""
        T_tip, frames = self._walk(q)
        p_tip = T_tip[:3, 3]
        J = np.zeros((6, self.dof))
        for i, (j, Tj) in enumerate(frames):
            z = Tj[:3, :3] @ j.axis
            if j.type == 'prismatic':
                J[:3, i] = z
            else:
                J[:3, i] = np.cross(z, p_tip - Tj[:3, 3])
                J[3:, i] = z
        return J

    def manipulability(self, q: Sequence[float]) -> float:
        Jp = self.jacobian(q)[:3]
        return float(math.sqrt(max(0.0, np.linalg.det(Jp @ Jp.T))))

    def within_limits(self, q: Sequence[float], tol: float = 1e-6) -> bool:
        q = np.asarray(q)
        return bool(np.all(q >= self.lower - tol) and np.all(q <= self.upper + tol))

    def clamp(self, q: Sequence[float]) -> np.ndarray:
        return np.clip(np.asarray(q, dtype=float), self.lower, self.upper)

    # ---------------- inverse kinematics ----------------
    def ik(self, target_pos: Sequence[float],
           approach: Optional[Sequence[float]] = None,
           tool_axis: Sequence[float] = (0.0, 0.0, 1.0),
           seeds: Optional[Sequence[Sequence[float]]] = None,
           n_random_seeds: int = 12,
           pos_tol: float = 2e-3, ang_tol: float = 0.05,
           max_iter: int = 300, damping: float = 0.02,
           fixed: Optional[Dict[int, float]] = None,
           rng: Optional[np.random.Generator] = None) -> IKResult:
        """Solve for joint angles.

        target_pos : desired tip position in base frame [m]
        approach   : optional unit vector (base frame) the tool axis should point along
        tool_axis  : which axis of the tip frame is the approach axis (tip-local)
        fixed      : {joint_index: value} joints held constant (e.g. wrist_roll)
        Returns the best solution found over all seeds (success flag tells
        whether tolerances were met *and* joint limits respected).
        """
        rng = rng or np.random.default_rng(0)
        target_pos = np.asarray(target_pos, dtype=float)
        a_des = None if approach is None else np.asarray(approach, float) / np.linalg.norm(approach)
        tool_axis = np.asarray(tool_axis, float)
        fixed = fixed or {}
        free = [i for i in range(self.dof) if i not in fixed]

        seed_list = [np.asarray(s, float) for s in (seeds or [])]
        seed_list.append((self.lower + self.upper) / 2)
        for _ in range(n_random_seeds):
            seed_list.append(rng.uniform(self.lower, self.upper))

        best: Optional[IKResult] = None
        for seed in seed_list:
            q = self.clamp(seed)
            for i, v in fixed.items():
                q[i] = v
            res = self._dls(q, target_pos, a_des, tool_axis, free, pos_tol, ang_tol, max_iter, damping)
            if best is None or self._score(res) < self._score(best):
                best = res
            if res.success:
                return res
        best.message = best.message or 'did not converge from any seed (target may be unreachable)'
        return best

    @staticmethod
    def _score(r: IKResult) -> float:
        return r.position_error + 0.05 * r.angle_error + (0 if r.success else 1.0)

    def _errors(self, q, p_des, a_des, tool_axis):
        T = self.fk(q)
        ep = p_des - T[:3, 3]
        if a_des is None:
            return ep, np.zeros(3), 0.0
        a = T[:3, :3] @ tool_axis
        ew = np.cross(a, a_des)              # rotation that brings a onto a_des
        ang = math.atan2(np.linalg.norm(ew), float(np.dot(a, a_des)))
        if np.linalg.norm(ew) > 1e-9:
            ew = ew / np.linalg.norm(ew) * ang
        elif ang > 1.0:                      # anti-parallel: pick any perpendicular
            perp = np.cross(a, [1, 0, 0])
            if np.linalg.norm(perp) < 1e-6:
                perp = np.cross(a, [0, 1, 0])
            ew = perp / np.linalg.norm(perp) * ang
        return ep, ew, ang

    def _dls(self, q, p_des, a_des, tool_axis, free, pos_tol, ang_tol, max_iter, lam):
        it = 0
        best_cost, stall = np.inf, 0
        for it in range(1, max_iter + 1):
            ep, ew, ang = self._errors(q, p_des, a_des, tool_axis)
            pe = float(np.linalg.norm(ep))
            cost = pe + 0.05 * ang
            if cost < best_cost - 1e-6:
                best_cost, stall = cost, 0
            else:
                stall += 1
                if stall > 25:          # stuck (usually against a joint limit)
                    break
            if pe < pos_tol and (a_des is None or ang < ang_tol):
                return IKResult(self.within_limits(q), q, pe, ang, it,
                                '' if self.within_limits(q) else 'joint limit violated')
            J = self.jacobian(q)[:, free]
            if a_des is None:
                J, e = J[:3], ep
            else:
                # Only the components of angular error perpendicular to the
                # approach axis matter; a 5-DOF arm cannot (and need not) fix
                # rotation about the approach axis.
                J = np.vstack([J[:3], 0.3 * J[3:]])
                e = np.concatenate([ep, 0.3 * ew])
            JJt = J @ J.T + (lam ** 2) * np.eye(J.shape[0])
            dq = J.T @ np.linalg.solve(JJt, e)
            step = np.linalg.norm(dq)
            if step > 0.3:
                dq *= 0.3 / step
            q = q.copy()
            q[free] += dq
            q = self.clamp(q)
        ep, ew, ang = self._errors(q, p_des, a_des, tool_axis)
        pe = float(np.linalg.norm(ep))
        ok = pe < pos_tol and (a_des is None or ang < ang_tol) and self.within_limits(q)
        return IKResult(ok, q, pe, ang, it, '' if ok else 'max iterations reached')
