"""Tests of costmap inflation, A* search and path smoothing."""

import math

import numpy as np
from omni_nav360.core.planning import (astar, build_costmap, downsample_occupancy, GridSpec,
                                       path_length, plan, polyline_cost, smooth_path)
import pytest


def test_astar_on_empty_grid_is_optimal():
    cost = np.ones((20, 30), np.float32)
    path = astar(cost, (0, 0), (10, 25))
    assert path[0] == (0, 0) and path[-1] == (10, 25)
    steps = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))
    assert steps == pytest.approx(15 + 10 * math.sqrt(2))       # octile distance


def test_astar_goes_through_the_gap():
    cost = np.ones((21, 21), np.float32)
    cost[:, 10] = np.inf
    cost[15, 10] = 1.0                                         # single gap
    path = astar(cost, (5, 2), (5, 18))
    assert (15, 10) in path
    assert all(np.isfinite(cost[r, c]) for r, c in path)


def test_astar_reports_unreachable_goal():
    cost = np.ones((10, 10), np.float32)
    cost[:, 5] = np.inf
    assert astar(cost, (0, 0), (0, 9)) is None


def test_costmap_lethal_radius():
    occ = np.zeros((41, 41), bool)
    occ[20, 20] = True
    cost, clearance = build_costmap(occ, 0.05, robot_radius=0.2, safety_margin=0.1)
    # cells closer than 0.3 m to the obstacle are lethal, farther ones are not
    assert np.isinf(cost[20, 20 + 5])                          # 0.25 m
    assert np.isfinite(cost[20, 20 + 7])                       # 0.35 m
    assert cost[20, 20 + 7] > cost[20, 20 + 15]                # cost decays with distance


def test_smoothing_shortens_but_stays_safe():
    occ = np.zeros((60, 60), bool)
    occ[20:40, 28:32] = True
    cost, _ = build_costmap(occ, 0.05, 0.2, 0.05)
    raw = astar(cost, (30, 5), (30, 55))
    smooth = smooth_path(raw, cost)
    assert len(smooth) < len(raw)
    for a, b in zip(smooth[:-1], smooth[1:]):
        n = 50
        for t in np.linspace(0, 1, n):
            r = int(round(a[0] + t * (b[0] - a[0])))
            c = int(round(a[1] + t * (b[1] - a[1])))
            assert np.isfinite(cost[r, c])


def test_plan_in_world_coordinates_and_blocked_check():
    spec = GridSpec(-2.0, -2.0, 0.1, 40, 40)
    occ = np.zeros((40, 40), bool)
    occ[10:30, 19:21] = True                                    # wall in the middle
    cost, _ = build_costmap(occ, 0.1, 0.2, 0.05)
    pts = plan(cost, spec, (-1.5, 0.0), (1.5, 0.0))
    assert pts is not None
    assert pts[0] == (-1.5, 0.0) and pts[-1] == (1.5, 0.0)
    assert path_length(pts) > 3.0                               # had to go around
    _, blocked = polyline_cost(pts, cost, spec)
    assert not blocked
    _, straight_blocked = polyline_cost([(-1.5, 0.0), (1.5, 0.0)], cost, spec)
    assert straight_blocked


def test_downsample_is_conservative():
    data = np.full((4, 4), -1, np.int8)
    data[0, 0] = 100
    data[3, 3] = 0
    occ, unk = downsample_occupancy(data, 2, 65)
    assert occ[0, 0] and not occ[1, 1]
    assert not unk[0, 0] and not unk[1, 1] and unk[0, 1]


def test_plan_inside_one_cell_still_leads_to_the_goal():
    """Final approach: start and goal in the same cell must give a usable 2-point path."""
    spec = GridSpec(-2.0, -2.0, 0.1, 40, 40)
    cost = np.ones((40, 40), np.float32)
    pts = plan(cost, spec, (0.51, 0.52), (0.58, 0.57))
    assert pts == [(0.51, 0.52), (0.58, 0.57)]


def test_narrow_zone_is_used_only_when_there_is_no_wider_route():
    res, radius = 0.05, 0.2
    occ = np.zeros((80, 80), bool)
    occ[:, 38:42] = True                       # wall across the map ...
    occ[10:21, 38:42] = False                  # ... with a tight gap (0.55 m)
    kw = {'safety_margin': 0.12, 'min_margin': 0.03}
    cost, clearance = build_costmap(occ, res, radius, **kw)
    assert np.isinf(cost[15, 40]) or cost[15, 40] >= 40.0       # the gap is narrow zone
    tight = astar(cost, (15, 5), (15, 75))
    assert tight is not None                   # passable, but only through the narrow zone
    assert max(cost[r, c] for r, c in tight) >= 40.0

    occ[50:70, 38:42] = False                  # now a wide door (1 m) exists as well
    cost, _ = build_costmap(occ, res, radius, **kw)
    wide = astar(cost, (15, 5), (15, 75))
    assert max(cost[r, c] for r, c in wide) < 40.0              # detour through the door
    assert any(50 <= r < 70 for r, c in wide if 38 <= c < 42)
