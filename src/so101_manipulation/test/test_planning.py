"""Trajectory, collision and grasp-planning tests (Phase C2/C3), pure python."""
import numpy as np
import pytest

from so101_manipulation.collision import CollisionChecker, box_at
from so101_manipulation.grasp_planner import GraspPlanner
from so101_manipulation.trajectory import check_limits, plan_waypoints, quintic_duration

HOME = np.array([0.0, -1.70, 1.60, 0.80, 0.0])
TABLE = dict(size=(0.70, 0.80, 0.42), center=(0.15, 0.0, -0.21))   # so101_pick_place.sdf


def test_quintic_respects_limits():
    wps = [np.zeros(5), np.array([1.0, -0.5, 0.8, 0.2, 2.0]), np.zeros(5)]
    v, a = np.full(5, 1.0), np.full(5, 2.0)
    pts = plan_waypoints(wps, v, a, dt=0.01)
    assert check_limits(pts, -np.full(5, 3.0), np.full(5, 3.0), v, a) == []
    assert np.allclose(pts[-1].q, 0.0) and np.allclose(pts[-1].qd, 0.0)
    assert pts[-1].t == pytest.approx(2 * quintic_duration(wps[0], wps[1], v, a), rel=1e-6)


def test_home_pose_is_collision_free(chain):
    cc = CollisionChecker(chain, [box_at('table', TABLE['size'], TABLE['center'])])
    assert cc.check(HOME).ok


def test_arm_through_table_is_detected(chain):
    cc = CollisionChecker(chain, [box_at('table', TABLE['size'], TABLE['center'])])
    q_down = np.array([0.0, 1.5, 0.0, 0.0, 0.0])      # shoulder pushed down into the table
    assert not cc.check(q_down).ok


@pytest.mark.parametrize('obj,place', [
    ((0.25, 0.00, 0.02), (0.15, 0.18, 0.0)),     # the default test-world setup
    ((0.20, -0.12, 0.02), (0.25, 0.10, 0.0)),
    ((0.30, 0.05, 0.02), (0.15, -0.18, 0.0)),
])
def test_pick_place_plan_feasible(chain, obj, place):
    cc = CollisionChecker(chain, [box_at('table', TABLE['size'], TABLE['center']),
                                  box_at('object', (0.04,) * 3, obj)])
    plan = GraspPlanner(chain, cc).plan(obj, 0.0, (0.04,) * 3, place)
    assert plan.ok, plan.message
    labels = [s.label for s in plan.steps]
    for must in ('pre_grasp', 'grasp', 'close', 'lift', 'pre_place', 'place', 'release', 'home'):
        assert must in labels
    by = {s.label: s for s in plan.steps if s.kind == 'arm'}
    assert np.linalg.norm(chain.fk(by['grasp'].q)[:3, 3] - obj) < 3e-3
    target_tool = np.array(place) + [0, 0, 0.02 + 0.003]
    assert np.linalg.norm(chain.fk(by['place'].q)[:3, 3] - target_tool) < 3e-3
    for s in by.values():
        assert chain.within_limits(s.q)
        assert cc.check(s.q, ignore=('object',)).ok


def test_unreachable_object_fails_cleanly(chain):
    cc = CollisionChecker(chain, [box_at('table', TABLE['size'], TABLE['center'])])
    plan = GraspPlanner(chain, cc).plan((0.8, 0.0, 0.02), 0.0, (0.04,) * 3, (0.15, 0.18, 0.0))
    assert not plan.ok
    assert 'no feasible grasp' in plan.message


# ---------------------------------------------------------------- mobile robot
# Geometry of mobile_manipulator.urdf.xacro expressed in arm_base_link:
#   arm base at base_link (0.32, 0, 0.12); LiDAR at base_link (0.45, 0, 0.03)
#   docked with the counter face 0.10 m in front of the LiDAR -> face at x = 0.23
#   counter top 2 cm below the arm base (0.40 m vs 0.42 m above ground)
MOBILE_BOXES = [
    box_at('chassis', (0.80, 0.56, 0.20), (-0.32, 0.0, -0.12)),
    box_at('lidar', (0.09, 0.09, 0.06), (0.13, 0.0, -0.09)),
    box_at('mast', (0.04, 0.04, 0.43), (-0.22, 0.0, 0.195)),
    box_at('counter', (0.60, 1.00, 0.40), (0.23 + 0.30, 0.0, -0.02 - 0.20)),
]
STOW = np.array([0.0, -1.70, 1.60, 0.80, 0.0])


def test_mobile_stow_and_observe_are_collision_free(chain):
    cc = CollisionChecker(chain, MOBILE_BOXES)
    assert cc.check(STOW).ok
    assert cc.check(np.array([1.2, -1.70, 1.60, 0.80, 0.0])).ok


@pytest.mark.parametrize('dy,yaw', [(0.0, 0.2), (-0.10, 0.0), (0.06, 0.6)])
def test_mobile_docked_pick_then_place(chain, dy, yaw):
    obj = np.array([0.23 + 0.08, dy, 0.0])      # cube centre 8 cm behind the counter face
    cc = CollisionChecker(chain, MOBILE_BOXES + [box_at('object', (0.04,) * 3, obj, yaw)])
    gp = GraspPlanner(chain, cc)
    pick = gp.pick_only(obj, yaw, (0.04,) * 3, STOW, stow=STOW)
    assert pick.ok, pick.message
    assert pick.steps[-1].label == 'stow_with_object'
    cc.remove_box('object')
    place = gp.place_only(np.array([0.31, 0.0, -0.02]), 0.0, (0.04,) * 3, STOW)
    assert place.ok, place.message


def test_demo_home_clear_of_cube(chain):
    cc = CollisionChecker(chain, [box_at('table', TABLE['size'], TABLE['center']),
                                  box_at('object', (0.04,) * 3, (0.25, 0.0, 0.02))])
    rep = cc.check(np.array([0.0, -1.70, 1.60, -0.50, 0.0]))
    assert rep.ok and rep.min_clearance > 0.05
