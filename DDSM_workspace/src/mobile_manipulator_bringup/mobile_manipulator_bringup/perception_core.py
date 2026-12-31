"""Colour-blob + depth object localisation (pure numpy, no OpenCV needed).

Pipeline for one RGB-D frame:
  1. HSV threshold -> mask of object-coloured pixels
  2. keep the largest 4-connected blob (rejects speckles / other objects)
  3. back-project blob pixels with the depth image and pinhole intrinsics
  4. transform points to the target frame (e.g. map), reject depth outliers
  5. top face = points within 1 cm of the highest point; centre xy = top-face
     centroid, centre z = top - height/2 (known object height)
  6. yaw = orientation of the minimum-area bounding rectangle of the top face
     (works for squares, where PCA is degenerate), returned modulo 90 deg
  7. confidence from blob size and agreement with the expected footprint
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np


@dataclass
class Detection:
    position: np.ndarray       # object centre in target frame
    yaw: float
    extent: np.ndarray         # measured top-face size (x, y) in its own axes
    n_pixels: int
    confidence: float


def rgb_to_hsv(rgb: np.ndarray) -> np.ndarray:
    """uint8 HxWx3 -> float HxWx3 with H in [0, 360), S, V in [0, 1]."""
    x = rgb.astype(np.float32) / 255.0
    r, g, b = x[..., 0], x[..., 1], x[..., 2]
    mx, mn = x.max(-1), x.min(-1)
    d = mx - mn
    h = np.zeros_like(mx)
    m = d > 1e-6
    rm = m & (mx == r)
    gm = m & (mx == g) & ~rm
    bm = m & ~rm & ~gm
    h[rm] = (60 * ((g[rm] - b[rm]) / d[rm])) % 360
    h[gm] = 60 * ((b[gm] - r[gm]) / d[gm]) + 120
    h[bm] = 60 * ((r[bm] - g[bm]) / d[bm]) + 240
    s = np.where(mx > 1e-6, d / np.maximum(mx, 1e-6), 0)
    return np.stack([h, s, mx], -1)


def color_mask(rgb, hue_ranges=((0, 15), (345, 360)), s_min=0.5, v_min=0.25) -> np.ndarray:
    hsv = rgb_to_hsv(rgb)
    h = hsv[..., 0]
    hm = np.zeros(h.shape, bool)
    for lo, hi in hue_ranges:
        hm |= (h >= lo) & (h <= hi)
    return hm & (hsv[..., 1] >= s_min) & (hsv[..., 2] >= v_min)


def largest_blob(mask: np.ndarray, stride: int = 1) -> np.ndarray:
    """Boolean mask of the largest 4-connected component."""
    H, W = mask.shape
    seen = np.zeros_like(mask)
    best = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        comp, q = [], deque([(r0, c0)])
        seen[r0, c0] = True
        while q:
            r, c = q.popleft()
            comp.append((r, c))
            for rr, cc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if 0 <= rr < H and 0 <= cc < W and mask[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    q.append((rr, cc))
        if len(comp) > len(best):
            best = comp
    out = np.zeros_like(mask)
    if best:
        rc = np.array(best)
        out[rc[:, 0], rc[:, 1]] = True
    return out


def backproject(mask, depth, fx, fy, cx, cy, d_min=0.05, d_max=4.0) -> np.ndarray:
    v, u = np.nonzero(mask)
    z = depth[v, u].astype(float)
    ok = np.isfinite(z) & (z > d_min) & (z < d_max)
    u, v, z = u[ok], v[ok], z[ok]
    return np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], -1)   # optical frame


def min_area_yaw(xy: np.ndarray, steps: int = 90):
    """Yaw in [0, pi/2) of the minimum-area enclosing rectangle and its extents."""
    best = (math.inf, 0.0, np.zeros(2))
    c = xy - xy.mean(0)
    for th in np.linspace(0, math.pi / 2, steps, endpoint=False):
        R = np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]])
        p = c @ R.T
        ext = p.max(0) - p.min(0)
        area = ext[0] * ext[1]
        if area < best[0]:
            best = (area, th, ext)
    return best[1], best[2]


def localize(rgb, depth, K: Sequence[float], T_target_cam: np.ndarray,
             object_size=(0.04, 0.04, 0.04), min_pixels: int = 30, **mask_kw) -> Optional[Detection]:
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    mask = color_mask(rgb, **mask_kw)
    if mask.sum() < min_pixels:
        return None
    blob = largest_blob(mask)
    n = int(blob.sum())
    if n < min_pixels:
        return None
    P = backproject(blob, depth, fx, fy, cx, cy)
    if len(P) < min_pixels // 2:
        return None
    # reject depth outliers (edges bleeding into the background)
    med = np.median(P[:, 2])
    P = P[np.abs(P[:, 2] - med) < 3 * max(object_size)]
    Pt = (T_target_cam[:3, :3] @ P.T).T + T_target_cam[:3, 3]
    top_z = np.percentile(Pt[:, 2], 95)
    top = Pt[Pt[:, 2] > top_z - 0.01]
    if len(top) < 5:
        return None
    yaw, ext = min_area_yaw(top[:, :2])
    centre = np.array([*top[:, :2].mean(0), top_z - object_size[2] / 2])
    # the top face is fully visible from above: its extent should match the footprint
    exp = np.array(object_size[:2])
    size_score = float(np.clip(1.0 - np.max(np.abs(np.sort(ext) - np.sort(exp)) / exp), 0.0, 1.0))
    pix_score = float(np.clip(n / (4 * min_pixels), 0.0, 1.0))
    return Detection(centre, yaw, ext, n, 0.5 * size_score + 0.5 * pix_score)
