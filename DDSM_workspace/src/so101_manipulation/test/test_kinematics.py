"""FK / Jacobian / IK consistency tests (Phase C1). Pure python - no ROS needed:
    cd src/so101_manipulation && python3 -m pytest test -q
"""
import math

import numpy as np
import pytest

from so101_manipulation.kinematics import (ARM_JOINTS, matrix_from_quat, matrix_to_rpy,
                                           quat_from_matrix, rpy_to_matrix)


def test_chain_matches_urdf(chain):
    assert chain.joint_names == ARM_JOINTS
    assert chain.dof == 5
    assert np.all(chain.lower < chain.upper)


def test_fk_zero_pose_is_finite_and_in_front(chain):
    T = chain.fk(np.zeros(5))
    assert np.all(np.isfinite(T))
    assert T[0, 3] > 0.2            # stretched arm points along +x of arm_base_link
    assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-9)


@pytest.mark.parametrize('seed', range(5))
def test_jacobian_matches_finite_difference(chain, seed):
    rng = np.random.default_rng(seed)
    q = rng.uniform(chain.lower, chain.upper)
    J = chain.jacobian(q)
    eps = 1e-6
    for i in range(chain.dof):
        dq = np.zeros(chain.dof)
        dq[i] = eps
        T1, T0 = chain.fk(q + dq), chain.fk(q - dq)
        v = (T1[:3, 3] - T0[:3, 3]) / (2 * eps)
        dR = (T1[:3, :3] - T0[:3, :3]) / (2 * eps) @ chain.fk(q)[:3, :3].T
        w = np.array([dR[2, 1], dR[0, 2], dR[1, 0]])
        assert np.allclose(J[:3, i], v, atol=1e-6)
        assert np.allclose(J[3:, i], w, atol=1e-6)


@pytest.mark.parametrize('seed', range(20))
def test_ik_position_roundtrip(chain, seed):
    rng = np.random.default_rng(100 + seed)
    q_true = rng.uniform(chain.lower * 0.9, chain.upper * 0.9)
    p = chain.fk(q_true)[:3, 3]
    res = chain.ik(p)
    assert res.success, res.message
    assert np.linalg.norm(chain.fk(res.q)[:3, 3] - p) < 2e-3
    assert chain.within_limits(res.q)


@pytest.mark.parametrize('seed', range(10))
def test_ik_position_and_approach_roundtrip(chain, seed):
    rng = np.random.default_rng(200 + seed)
    q_true = rng.uniform(chain.lower * 0.9, chain.upper * 0.9)
    T = chain.fk(q_true)
    res = chain.ik(T[:3, 3], approach=T[:3, 2])
    assert res.success, res.message
    T2 = chain.fk(res.q)
    assert np.linalg.norm(T2[:3, 3] - T[:3, 3]) < 2e-3
    assert math.acos(np.clip(np.dot(T2[:3, 2], T[:3, 2]), -1, 1)) < 0.05


def test_ik_unreachable_reports_failure(chain):
    res = chain.ik([1.5, 0.0, 0.0])
    assert not res.success
    assert res.position_error > 0.5
    assert chain.within_limits(res.q)       # never returns limit-violating joints


def test_ik_respects_fixed_joint(chain):
    q_true = np.array([0.2, -0.3, 0.6, 0.4, 0.7])
    p = chain.fk(q_true)[:3, 3]
    res = chain.ik(p, fixed={4: 0.7})
    assert res.success
    assert abs(res.q[4] - 0.7) < 1e-12


def test_boundary_configurations(chain):
    for q in (chain.lower, chain.upper, (chain.lower + chain.upper) / 2):
        assert np.all(np.isfinite(chain.fk(q)))
        assert chain.manipulability(q) >= 0.0


def test_singularity_has_low_manipulability(chain):
    """Fully stretched arm (max shoulder->tip distance) is a boundary singularity.
    Note: in this URDF the stretched pose is NOT q = 0 (elbow offset), so search for it."""
    best, q_str = -1.0, None
    for e in np.linspace(chain.lower[2], chain.upper[2], 121):
        for w in np.linspace(chain.lower[3], chain.upper[3], 61):
            q = np.array([0.0, 0.0, e, w, 0.0])
            P = chain.link_poses(q)
            d = np.linalg.norm(P[-1][:3, 3] - P[2][:3, 3])
            if d > best:
                best, q_str = d, q
    q_bent = np.array([0.0, -0.5, 0.9, 0.3, 0.0])
    assert chain.manipulability(q_str) < 0.1 * chain.manipulability(q_bent)


def test_rotation_helpers_roundtrip():
    rng = np.random.default_rng(3)
    for _ in range(50):
        r, p, y = rng.uniform(-3, 3), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)
        R = rpy_to_matrix(r, p, y)
        assert np.allclose(rpy_to_matrix(*matrix_to_rpy(R)), R, atol=1e-9)
        assert np.allclose(matrix_from_quat(*quat_from_matrix(R)), R, atol=1e-9)
