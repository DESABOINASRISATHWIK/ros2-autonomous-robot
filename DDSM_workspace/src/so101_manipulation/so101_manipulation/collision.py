"""Lightweight collision checking for the SO-101 (no ROS dependency).

The arm is approximated by capsules along its kinematic skeleton
(joint-frame origins from the URDF, see KinematicChain.link_poses) and
the environment by oriented boxes.  This is deliberately conservative
and cheap - good enough to reject IK solutions / trajectories that would
drive links through the table, the chassis, the LiDAR or the object
before they are sent to the controller.  It is NOT a replacement for a
mesh-level planner such as MoveIt.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .kinematics import KinematicChain, rpy_to_matrix


@dataclass
class Box:
    name: str
    size: Tuple[float, float, float]           # full extents [m]
    pose: np.ndarray = field(default_factory=lambda: np.eye(4))  # box centre in arm base frame

    def signed_distance(self, pts: np.ndarray) -> np.ndarray:
        """Signed distance of Nx3 points (base frame) to the box surface."""
        Tinv = np.linalg.inv(self.pose)
        local = (Tinv[:3, :3] @ pts.T).T + Tinv[:3, 3]
        h = np.asarray(self.size) / 2.0
        d = np.abs(local) - h
        outside = np.linalg.norm(np.maximum(d, 0.0), axis=1)
        inside = np.minimum(np.max(d, axis=1), 0.0)
        return outside + inside


def box_at(name: str, size, center, yaw: float = 0.0) -> Box:
    T = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = center
    return Box(name, tuple(size), T)


class JawGeometry:
    """Sample the URDF collision surfaces in the tool frame at a given jaw angle."""

    def __init__(self, urdf, chain, resolve_mesh):
        robot = ET.fromstring(urdf)
        self.tool_from_gripper = np.linalg.inv(chain.chain[-1].origin)
        self.jaw_joint = chain.all_joints['gripper']
        self.fixed = self._mesh_points(robot, self.jaw_joint.parent, resolve_mesh)
        self.moving = self._mesh_points(robot, self.jaw_joint.child, resolve_mesh)

    @staticmethod
    def _mesh_points(robot, link, resolve_mesh):
        samples = []
        stl_triangle = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)),
                                 ('attribute', '<u2')])
        for collision in robot.findall(f"./link[@name='{link}']/collision"):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                continue
            data = Path(resolve_mesh(mesh.attrib['filename'])).read_bytes()
            triangles = np.frombuffer(data, dtype=stl_triangle, offset=84)['vertices']
            points = np.concatenate((triangles.reshape(-1, 3), triangles.mean(axis=1)))
            points = np.unique(points, axis=0) * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            origin = collision.find('origin')
            if origin is not None:
                xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
                rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
                points = points @ rpy_to_matrix(*rpy).T + xyz
            samples.append(points)
        return np.concatenate(samples)

    def open_points(self, angle):
        moving = self.jaw_joint.local_tf(angle)
        points = np.vstack((self.fixed, self.moving @ moving[:3, :3].T + moving[:3, 3]))
        tool = self.tool_from_gripper
        return points @ tool[:3, :3].T + tool[:3, 3]

    @staticmethod
    def approach_clearance(chain, points, box, q_start, q_end):
        # The controller follows a straight segment in joint space with quintic
        # time scaling. Sample that same segment, including both endpoints.
        samples = max(2, int(np.ceil(np.max(np.abs(q_end - q_start)) / 0.015)) + 1)
        clearance = np.inf
        for q in np.linspace(q_start, q_end, samples):
            tool = chain.fk(q)
            clearance = min(clearance, box.signed_distance(
                points @ tool[:3, :3].T + tool[:3, 3]).min())
        return clearance


# Indices into KinematicChain.link_poses(q) for the SO-101 chain
# 0 base, 1 shoulder_pan, 2 shoulder_lift, 3 elbow_flex, 4 wrist_flex,
# 5 wrist_roll, 6 gripper_frame (tool)
DEFAULT_SEGMENTS = [
    # (from, to, radius, label)
    (2, 3, 0.025, 'upper_arm'),
    (3, 4, 0.022, 'forearm'),
    (4, 5, 0.022, 'wrist'),
    (5, 6, 0.015, 'gripper'),
]


@dataclass
class CollisionReport:
    ok: bool
    min_clearance: float
    hits: List[str]


class CollisionChecker:
    def __init__(self, chain: KinematicChain, boxes: Optional[List[Box]] = None,
                 segments=DEFAULT_SEGMENTS, margin: float = 0.002, samples_per_m: int = 100):
        self.chain = chain
        self.boxes: Dict[str, Box] = {b.name: b for b in (boxes or [])}
        self.segments = segments
        self.margin = margin
        self.samples_per_m = samples_per_m

    def set_box(self, box: Box):
        self.boxes[box.name] = box

    def remove_box(self, name: str):
        self.boxes.pop(name, None)

    def _sample(self, q) -> List[Tuple[str, np.ndarray, float]]:
        poses = self.chain.link_poses(q)
        out = []
        for a, b, r, label in self.segments:
            pa, pb = poses[a][:3, 3], poses[b][:3, 3]
            n = max(2, int(np.linalg.norm(pb - pa) * self.samples_per_m) + 1)
            t = np.linspace(0.0, 1.0, n)[:, None]
            out.append((label, pa + t * (pb - pa), r))
        return out

    def check(self, q, ignore: Sequence[str] = ()) -> CollisionReport:
        hits, min_c = [], np.inf
        for label, pts, r in self._sample(q):
            for name, box in self.boxes.items():
                if name in ignore:
                    continue
                c = float(np.min(box.signed_distance(pts))) - r
                min_c = min(min_c, c)
                if c < self.margin:
                    hits.append(f'{label}<->{name} ({c * 1000:.0f} mm)')
        return CollisionReport(not hits, float(min_c), hits)

    def check_path(self, qs: Sequence[Sequence[float]], ignore: Sequence[str] = ()) -> CollisionReport:
        worst = CollisionReport(True, np.inf, [])
        for q in qs:
            r = self.check(q, ignore)
            if r.min_clearance < worst.min_clearance:
                worst = CollisionReport(worst.ok and r.ok, r.min_clearance, worst.hits)
            if not r.ok:
                return CollisionReport(False, r.min_clearance, r.hits)
        return worst
