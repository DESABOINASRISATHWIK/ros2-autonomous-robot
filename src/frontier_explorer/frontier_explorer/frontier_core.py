"""Frontier detection / clustering / goal selection (pure numpy, no ROS).

Grid convention = nav_msgs/OccupancyGrid: row-major, index = y * width + x,
values -1 unknown, 0..100 occupancy probability.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

UNKNOWN = -1


@dataclass
class Frontier:
    cells: np.ndarray          # Nx2 (row, col)
    centroid_rc: Tuple[float, float]
    goal_rc: Tuple[int, int]   # reachable free cell used as navigation goal

    @property
    def size(self) -> int:
        return len(self.cells)


def frontier_mask(grid: np.ndarray, free_thresh: int = 25) -> np.ndarray:
    """Free cells (0 <= v < free_thresh) with at least one 4-connected unknown neighbour."""
    free = (grid >= 0) & (grid < free_thresh)
    unk = grid == UNKNOWN
    nb = np.zeros_like(unk)
    nb[1:, :] |= unk[:-1, :]
    nb[:-1, :] |= unk[1:, :]
    nb[:, 1:] |= unk[:, :-1]
    nb[:, :-1] |= unk[:, 1:]
    m = free & nb
    m[0, :] = m[-1, :] = m[:, 0] = m[:, -1] = False
    return m


def cluster(mask: np.ndarray) -> List[np.ndarray]:
    """8-connected components of a boolean mask -> list of Nx2 (row, col)."""
    seen = np.zeros_like(mask, dtype=bool)
    H, W = mask.shape
    out = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        q = deque([(r0, c0)])
        seen[r0, c0] = True
        comp = []
        while q:
            r, c = q.popleft()
            comp.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < H and 0 <= cc < W and mask[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        q.append((rr, cc))
        out.append(np.array(comp))
    return out


def safe_goal(cells: np.ndarray, grid: np.ndarray, cost: Optional[np.ndarray],
              cost_thresh: int = 50, search_radius: int = 10, free_thresh: int = 25
              ) -> Optional[Tuple[int, int]]:
    """Pick the frontier cell nearest the cluster centroid, then if it lies in
    high cost (too close to obstacles for the footprint) move to the nearest
    free, low-cost KNOWN cell within search_radius."""
    cen = cells.mean(axis=0)
    r, c = cells[np.argmin(np.sum((cells - cen) ** 2, axis=1))]
    H, W = grid.shape

    def ok(rr, cc):
        if not (0 <= rr < H and 0 <= cc < W):
            return False
        if not (0 <= grid[rr, cc] < free_thresh):
            return False
        if cost is not None and cost.shape == grid.shape and cost[rr, cc] >= cost_thresh:
            return False
        return True
    if ok(r, c):
        return int(r), int(c)
    best, bd = None, np.inf
    for dr in range(-search_radius, search_radius + 1):
        for dc in range(-search_radius, search_radius + 1):
            d = dr * dr + dc * dc
            if d < bd and d <= search_radius ** 2 and ok(r + dr, c + dc):
                best, bd = (int(r + dr), int(c + dc)), d
    return best


def split_cluster(comp: np.ndarray, max_size: int) -> List[np.ndarray]:
    """Split a large cluster (e.g. the ring around the start area, where every
    direction is unknown) into angular segments of <= ~max_size cells so each
    direction gets its own goal instead of one goal at an arbitrary spot."""
    if len(comp) <= max_size:
        return [comp]
    cen = comp.mean(axis=0)
    order = np.argsort(np.arctan2(comp[:, 0] - cen[0], comp[:, 1] - cen[1]))
    n = int(np.ceil(len(comp) / max_size))
    return [comp[idx] for idx in np.array_split(order, n)]


def find_frontiers(grid: np.ndarray, cost: Optional[np.ndarray] = None, min_size: int = 8,
                   max_size: int = 40, **kw) -> List[Frontier]:
    out = []
    comps = [part for c in cluster(frontier_mask(grid)) for part in split_cluster(c, max_size)]
    for comp in comps:
        if len(comp) < min_size:
            continue
        g = safe_goal(comp, grid, cost, **kw)
        if g is None:
            continue
        cen = comp.mean(axis=0)
        out.append(Frontier(comp, (float(cen[0]), float(cen[1])), g))
    return out


def score(size_m: float, dist_m: float, gain_weight: float = 1.0, dist_weight: float = 0.5) -> float:
    """Higher is better: information gain (frontier length) minus travel cost."""
    return gain_weight * size_m - dist_weight * dist_m


def select(frontiers: Sequence[Frontier], robot_xy, to_world, resolution: float,
           blacklist: Sequence[Tuple[float, float]] = (), blacklist_radius: float = 0.8,
           min_dist: float = 0.6, max_dist: float = 15.0, **score_kw):
    """Return (frontier, goal_xy, score) of the best candidate or None."""
    best = None
    for f in frontiers:
        gx, gy = to_world(*f.goal_rc)
        d = float(np.hypot(gx - robot_xy[0], gy - robot_xy[1]))
        if d < min_dist or d > max_dist:
            continue
        if any(np.hypot(gx - bx, gy - by) < blacklist_radius for bx, by in blacklist):
            continue
        s = score(f.size * resolution, d, **score_kw)
        if best is None or s > best[2]:
            best = (f, (gx, gy), s)
    return best
