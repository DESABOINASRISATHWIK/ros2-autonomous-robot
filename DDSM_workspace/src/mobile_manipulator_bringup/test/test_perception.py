"""Synthetic RGB-D render of a cube on a counter -> check localisation accuracy."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from mobile_manipulator_bringup.perception_core import localize, min_area_yaw  # noqa: E402

W, H, HFOV = 320, 240, 1.2
FX = W / 2 / math.tan(HFOV / 2)
K = [FX, 0, W / 2, 0, FX, H / 2, 0, 0, 1]


def cam_pose(pos, pitch, yaw=0.0):
    """Camera optical frame in world: camera_link x fwd pitched down, optical z fwd."""
    cp, sp = math.cos(pitch), math.sin(pitch)
    R_link = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])          # Ry(pitch)
    R_opt = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])              # link <- optical
    cy, sy = math.cos(yaw), math.sin(yaw)
    R_yaw = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = R_yaw @ R_link @ R_opt
    T[:3, 3] = pos
    return T


def ray_box(o, d, c, half, yaw):
    """Slab intersection of rays (N,3) with an oriented box; returns t (inf if miss)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    R = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ol = (o - c) @ R
    dl = d @ R
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (-half - ol) / dl
        t2 = (half - ol) / dl
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmax > 0)
    return np.where(hit, np.maximum(tmin, 0), np.inf)


def render(T_wc, cube_c, cube_yaw, size=0.04):
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    dirs_opt = np.stack([(u - K[2]) / FX, (v - K[5]) / FX, np.ones_like(u, float)], -1).reshape(-1, 3)
    d = dirs_opt @ T_wc[:3, :3].T
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    o = np.broadcast_to(T_wc[:3, 3], d.shape)
    t_cube = ray_box(o, d, np.array(cube_c), np.full(3, size / 2), cube_yaw)
    t_counter = ray_box(o, d, np.array([3.3, 1.0, 0.2]), np.array([0.3, 0.5, 0.2]), 0.0)
    t_floor = np.where(d[:, 2] < 0, -o[:, 2] / d[:, 2], np.inf)
    t = np.stack([t_cube, t_counter, t_floor], 1)
    idx = np.argmin(t, 1)
    tt = t[np.arange(len(t)), idx]
    rgb = np.zeros((len(t), 3), np.uint8)
    rgb[idx == 0] = (230, 15, 15)
    rgb[idx == 1] = (140, 100, 60)
    rgb[idx == 2] = (180, 180, 180)
    depth_z = tt * (d @ T_wc[:3, 2])           # optical-frame z
    depth_z[~np.isfinite(tt)] = np.nan
    return rgb.reshape(H, W, 3), depth_z.reshape(H, W)


@pytest.mark.parametrize('yaw', [0.0, 0.2, 0.6])
def test_cube_localisation_accuracy(yaw):
    # Match the forward, side-mounted combined-robot camera when docked.
    T_wc = cam_pose([2.72 + 0.16, 1.0 - 0.12, 0.09122 + 0.60],
                    pitch=0.82, yaw=0.54)
    cube = [3.08, 1.0, 0.42]
    rgb, depth = render(T_wc, cube, yaw)
    det = localize(rgb, depth, K, T_wc, min_pixels=20)
    assert det is not None
    assert np.linalg.norm(det.position - cube) < 0.01
    err = (det.yaw - yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
    assert abs(err) < math.radians(5)
    assert det.confidence > 0.6


def test_no_object_no_detection():
    T_wc = cam_pose([2.88, 0.88, 0.69122], pitch=0.82, yaw=0.54)
    rgb, depth = render(T_wc, [10, 10, -5], 0.0)   # cube out of view
    assert localize(rgb, depth, K, T_wc) is None


def test_min_area_yaw_square():
    th = 0.3
    pts = np.array([[x, y] for x in np.linspace(-0.02, 0.02, 9) for y in np.linspace(-0.02, 0.02, 9)])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    yaw, ext = min_area_yaw(pts @ R.T)
    assert abs(yaw - th) < math.radians(2)
    assert np.allclose(ext, 0.04, atol=0.003)
