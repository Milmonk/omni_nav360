"""Tests of the holonomic controller and its 360-degree safety filter."""

import numpy as np
from omni_nav360.core.holonomic import (ControllerParams, limit_acceleration, lookahead_point,
                                        reference_velocity, safety_filter)
import pytest

P = ControllerParams()


def test_lookahead_point_on_straight_path():
    path = np.stack([np.linspace(0, 5, 51), np.zeros(51)], 1)
    target, closest, remaining = lookahead_point(path, np.array([1.0, 0.1]), 0.6)
    assert closest == 10
    assert target[0] == pytest.approx(1.6, abs=0.11)
    assert remaining == pytest.approx(4.0 + 0.1, abs=0.02)


def test_reference_velocity_slows_down_near_goal():
    path = np.stack([np.linspace(0, 1, 11), np.zeros(11)], 1)
    v_far, *_ = reference_velocity(np.stack([np.linspace(0, 5, 51), np.zeros(51)], 1),
                                   np.zeros(2), P)
    v_near, *_ = reference_velocity(path, np.array([0.9, 0.0]), P)
    assert np.linalg.norm(v_far) == pytest.approx(P.max_speed)
    assert np.linalg.norm(v_near) < 0.2


def test_free_space_does_not_change_velocity():
    v, report = safety_filter(np.array([0.4, 0.1]), np.zeros((0, 2)), P)
    assert np.allclose(v, [0.4, 0.1])


def test_obstacle_ahead_stops_forward_motion_but_allows_sidestep():
    obstacle = np.array([[P.robot_radius + 0.05, 0.0]])       # 5 cm in front
    v, report = safety_filter(np.array([0.4, 0.0]), obstacle, P)
    assert v[0] <= 1e-9
    v_side, _ = safety_filter(np.array([0.0, 0.4]), obstacle, P)
    assert v_side[1] > 0.3                                     # holonomic side-step allowed


def test_obstacle_behind_only_limits_backward_motion():
    """360-degree safety: obstacles behind the robot are respected as well."""
    behind = np.array([[-(P.robot_radius + 0.05), 0.0]])
    v_fwd, _ = safety_filter(np.array([0.4, 0.0]), behind, P)
    v_back, _ = safety_filter(np.array([-0.4, 0.0]), behind, P)
    assert v_fwd[0] > 0.35
    assert v_back[0] >= -1e-9


def test_braking_limit_grows_with_distance():
    speeds = []
    for d in (0.4, 0.6, 1.0):
        v, _ = safety_filter(np.array([0.5, 0.0]), np.array([[P.robot_radius + d, 0.0]]), P)
        speeds.append(np.linalg.norm(v))
    assert speeds[0] < speeds[1] <= speeds[2]


def test_acceleration_limit():
    v = limit_acceleration(np.array([1.0, 0.0]), np.zeros(2), max_accel=0.8, dt=0.05)
    assert np.linalg.norm(v) == pytest.approx(0.04)
