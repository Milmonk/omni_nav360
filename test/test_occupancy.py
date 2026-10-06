"""Tests of the log-odds occupancy grid."""

import math

import numpy as np
from omni_nav360.core.occupancy import LogOddsGrid
from omni_nav360.core.planning import GridSpec


def make_grid():
    return LogOddsGrid(GridSpec(-5.0, -5.0, 0.05, 200, 200))


def cell_value(grid, x, y):
    r, c = grid.spec.world_to_cell(x, y)
    return grid.to_occupancy_data()[r, c]


def test_hit_marks_obstacle_and_free_space():
    grid = make_grid()
    for _ in range(4):
        grid.integrate_scan((0.0, 0.0, 0.0), np.array([0.0]), np.array([2.0]), 4.5)
    assert cell_value(grid, 2.0, 0.0) > 65            # occupied
    assert 0 <= cell_value(grid, 1.0, 0.0) < 35       # free
    assert cell_value(grid, 3.0, 0.0) == -1           # behind the obstacle: unknown


def test_beam_without_detection_clears_up_to_trusted_range():
    grid = make_grid()
    grid.integrate_scan((0.0, 0.0, 0.0), np.array([math.pi / 2]), np.array([np.inf]), 3.0)
    assert 0 <= cell_value(grid, 0.0, 2.5) < 50
    assert cell_value(grid, 0.0, 3.5) == -1


def test_scan_is_transformed_by_robot_pose():
    grid = make_grid()
    for _ in range(4):
        grid.integrate_scan((1.0, 1.0, math.pi / 2), np.array([0.0]), np.array([1.5]), 4.5)
    assert cell_value(grid, 1.0, 2.5) > 65            # beam 0 points along world +y
