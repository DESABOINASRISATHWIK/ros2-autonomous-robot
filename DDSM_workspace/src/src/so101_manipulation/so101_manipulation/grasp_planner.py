"""Pick-and-place motion planning for the SO-101 (no ROS dependency).

Given the object pose and the place pose expressed in the ARM BASE frame
(arm_base_link), produce the joint-space waypoint sequence

    home -> pre_grasp -> grasp -> [close] -> lift -> carry
         -> pre_place -> place -> [open] -> retreat -> home

Every waypoint is solved with the URDF-based IK, kept inside joint limits
and checked against the collision boxes.  Top-down grasps are tried first;
if the object is too far for a vertical approach, progressively tilted
approach directions are tried (tilting extends the reach of a 5-DOF arm).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .collision import CollisionChecker, JawGeometry, box_at
from .kinematics import KinematicChain

# Tool-frame conventions for gripper_frame_link (verified with FK on the URDF):
#   +Z  = approach direction (points out of the jaws)
#   +X  = jaw closing direction (moving jaw rotates about gripper_link Y)
TOOL_APPROACH_AXIS = np.array([0.0, 0.0, 1.0])
TOOL_CLOSING_AXIS = np.array([1.0, 0.0, 0.0])


@dataclass
class Step:
    label: str
    kind: str                       # 'arm' | 'gripper' | 'attach' | 'detach'
    q: Optional[np.ndarray] = None  # arm joints for kind == 'arm'
    gripper: Optional[float] = None
    speed: float = 1.0              # speed scale for this arm segment


@dataclass
class PickPlacePlan:
    ok: bool
    steps: List[Step] = field(default_factory=list)
    message: str = ''


@dataclass
class GraspConfig:
    home: Sequence[float] = (0.0, -1.70, 1.60, 0.80, 0.0)   # folded, compact
    pre_grasp_offset: float = 0.06      # m along -approach
    lift_height: float = 0.06           # m straight up after closing
    place_clearance: float = 0.003      # m between object and surface on release
    gripper_open: float = 0.77          # rad, clears the cube with both pads alongside it
    gripper_closed: float = 0.0         # rad command when grasping (stalls on object)
    grasp_depth: float = 0.0            # m: tool point relative to object centre (+ = deeper)
    tilt_angles_deg: Sequence[float] = (0, 15, 30, 45, 60)
    approach_speed: float = 0.3         # speed scale near the object
    use_attach: bool = True             # DetachableJoint virtual grasp in Gazebo


def approach_vector(obj_xy: np.ndarray, tilt_deg: float) -> np.ndarray:
    """Downward unit vector tilted (away from the arm base) by tilt_deg."""
    th = math.radians(tilt_deg)
    r = np.linalg.norm(obj_xy)
    radial = obj_xy / r if r > 1e-6 else np.array([1.0, 0.0])
    return np.array([radial[0] * math.sin(th), radial[1] * math.sin(th), -math.cos(th)])


class GraspPlanner:
    def __init__(self, chain: KinematicChain, checker: Optional[CollisionChecker] = None,
                 config: Optional[GraspConfig] = None, jaw_geometry: Optional[JawGeometry] = None):
        self.chain = chain
        self.checker = checker
        self.cfg = config or GraspConfig()
        self.jaw_geometry = jaw_geometry

    # ------------------------------------------------------------------
    def solve(self, pos, approach, seed, roll_target_yaw: Optional[float] = None,
              ignore: Sequence[str] = (), fixed_roll: Optional[float] = None
              ) -> Tuple[Optional[np.ndarray], str]:
        seeds = [seed, self.cfg.home]
        fixed = None if fixed_roll is None else {4: float(fixed_roll)}
        res = self.chain.ik(pos, approach=approach, tool_axis=TOOL_APPROACH_AXIS, seeds=seeds,
                            fixed=fixed)
        if not res.success:
            return None, f'IK failed ({res.message}, err {res.position_error * 1000:.1f} mm)'
        q = res.q
        if roll_target_yaw is not None and fixed_roll is None:
            q2 = self._align_roll(q, pos, approach, roll_target_yaw)
            if q2 is not None:
                q = q2
        if self.checker is not None:
            rep = self.checker.check(q, ignore=ignore)
            if not rep.ok:
                return None, 'collision: ' + ', '.join(rep.hits)
        return q, ''

    def _align_roll(self, q, pos, approach, yaw) -> Optional[np.ndarray]:
        """Rotate the wrist so the jaw closing axis is parallel to one of the
        object's horizontal faces' normals (yaw or yaw+90deg)."""
        lo, hi = self.chain.lower[4], self.chain.upper[4]
        targets = [np.array([math.cos(yaw + k * math.pi / 2), math.sin(yaw + k * math.pi / 2), 0.0])
                   for k in range(4)]
        best, best_cost = None, np.inf
        for roll in np.linspace(lo, hi, 181):
            qq = q.copy()
            qq[4] = roll
            R = self.chain.fk(qq)[:3, :3]
            c = R @ TOOL_CLOSING_AXIS
            mis = min(math.acos(np.clip(abs(np.dot(c, t)), -1, 1)) for t in targets)
            cost = mis + 0.05 * abs(roll - q[4])
            if cost < best_cost:
                best, best_cost = roll, cost
        if best is None:
            return None
        res = self.chain.ik(pos, approach=approach, tool_axis=TOOL_APPROACH_AXIS,
                            seeds=[np.r_[q[:4], best]], fixed={4: best}, n_random_seeds=4)
        return res.q if res.success else None

    def solve_offset(self, pos, xy_ref, base_tilt, seed, ignore=()) -> Tuple[Optional[np.ndarray], str]:
        """(seed[4], the wrist roll of the grasp, is kept fixed so the jaws do
        not rotate while descending onto / rising from the object.)"""
        """Solve a free-space waypoint (pre-grasp / lift / retreat). The tool
        must point downward but the tilt may differ from the grasp tilt -
        near the wrist_flex limit a vertical tool is often infeasible high
        above the table."""
        msgs = []
        for dt in (0, 15, 30, 45, -15):
            tilt = base_tilt + dt
            if tilt < 0 or tilt > 75:
                continue
            q, m = self.solve(pos, approach_vector(np.asarray(xy_ref)[:2], tilt), seed, None, ignore,
                              fixed_roll=seed[4])
            if q is not None:
                return q, ''
            msgs.append(m)
        return None, msgs[0] if msgs else 'no tilt tried'

    # ------------------------------------------------------------------
    def plan(self, obj_pos, obj_yaw: float, obj_size: Sequence[float],
             place_pos, place_yaw: float = 0.0,
             q_start: Optional[Sequence[float]] = None) -> PickPlacePlan:
        """obj_pos: object CENTRE (arm base frame). place_pos: point on the
        support surface where the object's BOTTOM centre should end up."""
        cfg = self.cfg
        obj_pos = np.asarray(obj_pos, float)
        place_pos = np.asarray(place_pos, float)
        h = float(obj_size[2])
        home = np.asarray(cfg.home, float)
        q_start = home if q_start is None else np.asarray(q_start, float)

        open_jaws = (self.jaw_geometry.open_points(cfg.gripper_open)
                     if self.jaw_geometry is not None else None)
        object_box = box_at('object', obj_size, obj_pos, obj_yaw)
        errors = []
        for tilt in cfg.tilt_angles_deg:
            a_pick = approach_vector(obj_pos[:2], tilt)
            grasp_p = obj_pos + a_pick * cfg.grasp_depth
            pre_p = grasp_p - a_pick * cfg.pre_grasp_offset
            lift_p = grasp_p + np.array([0, 0, cfg.lift_height])
            q_grasp, e2 = self.solve(grasp_p, a_pick, q_start, obj_yaw, ignore=('object',))
            if q_grasp is None:
                errors.append(f'tilt {tilt}: grasp {e2}')
                continue
            q_pre, e1 = self.solve_offset(pre_p, obj_pos, tilt, q_grasp)
            if q_pre is None:
                errors.append(f'tilt {tilt}: pre-grasp {e1}')
                continue
            if open_jaws is not None:
                clearance = self.jaw_geometry.approach_clearance(
                    self.chain, open_jaws, object_box, q_pre, q_grasp)
                if clearance < 0.003:
                    errors.append(f'tilt {tilt}: open jaw clearance {clearance * 1000:.1f} mm')
                    continue
            q_lift, e3 = self.solve_offset(lift_p, obj_pos, tilt, q_grasp, ignore=('object',))
            if q_lift is None:
                errors.append(f'tilt {tilt}: lift {e3}')
                continue
            break
        else:
            return PickPlacePlan(False, message='no feasible grasp: ' + '; '.join(errors))

        # place: object centre ends at surface + h/2 + clearance
        place_centre = place_pos + np.array([0, 0, h / 2 + cfg.place_clearance])
        errors_p = []
        for tilt in cfg.tilt_angles_deg:
            a_place = approach_vector(place_centre[:2], tilt)
            tool_place = place_centre + a_place * cfg.grasp_depth
            pre_place = tool_place - a_place * cfg.pre_grasp_offset
            q_place, e5 = self.solve(tool_place, a_place, q_lift, place_yaw, ignore=('object',))
            if q_place is None:
                errors_p.append(f'tilt {tilt}: place {e5}')
                continue
            q_pp, e4 = self.solve_offset(pre_place, place_centre, tilt, q_place, ignore=('object',))
            if q_pp is None:
                errors_p.append(f'tilt {tilt}: pre-place {e4}')
                continue
            break
        else:
            return PickPlacePlan(False, message='no feasible place: ' + '; '.join(errors_p))

        steps = [
            Step('open', 'gripper', gripper=cfg.gripper_open),
            Step('pre_grasp', 'arm', q=q_pre),
            Step('grasp', 'arm', q=q_grasp, speed=cfg.approach_speed),
            Step('close', 'gripper', gripper=cfg.gripper_closed),
        ]
        if cfg.use_attach:
            steps.append(Step('attach', 'attach'))
        steps += [
            Step('lift', 'arm', q=q_lift, speed=cfg.approach_speed),
            Step('pre_place', 'arm', q=q_pp),
            Step('place', 'arm', q=q_place, speed=cfg.approach_speed),
        ]
        if cfg.use_attach:
            steps.append(Step('detach', 'detach'))
        steps += [
            Step('release', 'gripper', gripper=cfg.gripper_open),
            Step('retreat', 'arm', q=q_pp, speed=cfg.approach_speed),
            Step('home', 'arm', q=home),
        ]
        return PickPlacePlan(True, steps, 'ok')

    def pick_only(self, obj_pos, obj_yaw, obj_size, q_start=None, stow=None) -> PickPlacePlan:
        """Grasp and return to a stow pose holding the object (for transport)."""
        full = self.plan(obj_pos, obj_yaw, obj_size, place_pos=np.asarray(obj_pos) - [0, 0, obj_size[2] / 2],
                         place_yaw=obj_yaw, q_start=q_start)
        if not full.ok:
            return full
        idx = [s.label for s in full.steps].index('lift')
        stow_q = np.asarray(stow if stow is not None else self.cfg.home, float)
        steps = full.steps[:idx + 1] + [Step('stow_with_object', 'arm', q=stow_q)]
        return PickPlacePlan(True, steps, 'ok')

    def place_only(self, place_pos, place_yaw, obj_size, q_start=None) -> PickPlacePlan:
        """From a stowed carry pose, place the held object and return home."""
        cfg = self.cfg
        place_pos = np.asarray(place_pos, float)
        h = float(obj_size[2])
        q_start = np.asarray(q_start if q_start is not None else cfg.home, float)
        place_centre = place_pos + np.array([0, 0, h / 2 + cfg.place_clearance])
        errs = []
        for tilt in cfg.tilt_angles_deg:
            a = approach_vector(place_centre[:2], tilt)
            tool = place_centre + a * cfg.grasp_depth
            q_pl, e2 = self.solve(tool, a, q_start, place_yaw, ignore=('object',))
            if q_pl is None:
                errs.append(f'tilt {tilt}: {e2}')
                continue
            q_pp, e1 = self.solve_offset(tool - a * cfg.pre_grasp_offset, place_centre, tilt, q_pl,
                                         ignore=('object',))
            if q_pp is None:
                errs.append(f'tilt {tilt}: {e1}')
                continue
            steps = [Step('pre_place', 'arm', q=q_pp), Step('place', 'arm', q=q_pl, speed=cfg.approach_speed)]
            if cfg.use_attach:
                steps.append(Step('detach', 'detach'))
            steps += [Step('release', 'gripper', gripper=cfg.gripper_open),
                      Step('retreat', 'arm', q=q_pp, speed=cfg.approach_speed),
                      Step('home', 'arm', q=np.asarray(cfg.home, float))]
            return PickPlacePlan(True, steps, 'ok')
        return PickPlacePlan(False, message='no feasible place: ' + '; '.join(errs))
