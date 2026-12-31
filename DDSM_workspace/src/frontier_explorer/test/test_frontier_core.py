"""Pure-numpy tests for frontier detection / clustering / selection."""
import numpy as np

from frontier_explorer.frontier_core import cluster, find_frontiers, frontier_mask, select


def make_grid():
    g = np.full((40, 40), -1, dtype=np.int16)
    g[5:35, 5:20] = 0          # explored free room, unknown to the right (x >= 20)
    g[5:35, 5] = 100           # walls
    g[5, 5:20] = 100
    g[34, 5:20] = 100
    return g


def test_frontier_is_boundary_between_free_and_unknown():
    m = frontier_mask(make_grid())
    cols = np.unique(np.nonzero(m)[1])
    assert list(cols) == [19]


def test_clustering_and_size_filter():
    g = make_grid()
    g[20, 10] = -1             # single unknown cell inside the room -> tiny frontier ring
    comps = cluster(frontier_mask(g))
    assert len(comps) == 2
    fr = find_frontiers(g, min_size=8)
    assert len(fr) == 1 and fr[0].size >= 25


def test_goal_moved_out_of_high_cost():
    g = make_grid()
    cost = np.zeros_like(g)
    cost[:, 17:20] = 90        # inflated band along the frontier
    fr = find_frontiers(g, cost, min_size=8)
    r, c = fr[0].goal_rc
    assert cost[r, c] < 50 and g[r, c] == 0


def test_select_respects_blacklist_and_min_distance():
    g = make_grid()
    fr = find_frontiers(g, min_size=8)
    to_world = lambda r, c: (c * 0.1, r * 0.1)   # noqa: E731
    gx, gy = to_world(*fr[0].goal_rc)
    assert select(fr, (gx - 1.0, gy), to_world, 0.1) is not None
    assert select(fr, (gx - 1.0, gy), to_world, 0.1, blacklist=[(gx, gy)]) is None
    assert select(fr, (gx, gy), to_world, 0.1, min_dist=0.5) is None


def test_ring_frontier_is_split_into_directions():
    """At start-up the explored area is surrounded by unknown on all sides: one
    ring-shaped cluster must still yield several goals, one per direction."""
    g = np.full((60, 60), -1, dtype=np.int16)
    g[10:50, 10:30] = 0
    fr = find_frontiers(g, min_size=8, max_size=40)
    assert len(fr) >= 3
    to_world = lambda r, c: (c * 0.05, r * 0.05)   # noqa: E731
    assert select(fr, (0.8, 1.5), to_world, 0.05) is not None
