"""Tests of the ground-truth evaluation (the referee)."""

import math

import numpy as np
from omni_nav360.core.evaluation import RunEvaluator, session_statistics
from omni_nav360.core.geometry import Obstacle
import pytest

WALL = Obstacle('wall', 'box', 3.0, 0.0, size_x=0.2, size_y=20.0)        # face at x = 2.9
ANGLES = -math.pi + (np.arange(360) + 0.5) * 2 * math.pi / 360


def drive(evaluator, x_end, steps=100):
    for i in range(steps + 1):
        evaluator.add_pose(0.02 * i, x_end * i / steps, 0.0, 0.0)


def test_clearance_distance_and_no_rotation():
    ev = RunEvaluator([WALL], robot_radius=0.2)
    drive(ev, 2.0)
    s = ev.summary(duration=2.0, reference_length=2.0)
    assert s['collisions'] == 0
    assert s['min_clearance_m'] == pytest.approx(0.7, abs=1e-3)      # 2.9 - 2.0 - 0.2
    assert s['distance_m'] == pytest.approx(2.0, abs=1e-3)
    assert s['path_efficiency'] == pytest.approx(1.0, abs=1e-3)
    assert s['total_rotation_deg'] == 0.0


def test_collision_is_counted_once_per_contact():
    ev = RunEvaluator([WALL], robot_radius=0.2)
    hits = [ev.add_pose(0.02 * i, x, 0.0, 0.0) for i, x in
            enumerate([2.0, 2.6, 2.75, 2.8, 2.5, 2.0])]
    assert ev.collisions == 1
    assert [h is not None for h in hits] == [False, False, True, False, False, False]
    assert ev.summary(1.0)['min_clearance_m'] < 0.0


def test_perfect_scan_has_zero_error_and_full_detection():
    ev = RunEvaluator([WALL], robot_radius=0.2)
    ev.add_pose(0.0, 0.0, 0.0, 0.0)
    truth = np.where(np.abs(ANGLES) < math.pi / 2, 2.9 / np.cos(ANGLES), np.inf)
    truth[truth > 6.0] = np.inf
    ev.add_scan(0.0, ANGLES, truth, range_max=6.0)
    acc = ev.vision_accuracy()
    assert acc['vision_range_mae_m'] < 0.005
    assert acc['vision_detection_rate'] == 1.0
    assert acc['vision_phantom_rate'] == 0.0


def test_phantom_obstacle_is_reported():
    ev = RunEvaluator([WALL], robot_radius=0.2)
    ev.add_pose(0.0, 0.0, 0.0, 0.0)
    scan = np.full(360, np.inf)
    scan[0:10] = 1.0                                  # something seen behind the robot
    ev.add_scan(0.0, ANGLES, scan, range_max=6.0)
    assert ev._phantoms == 10


def test_session_statistics():
    stats = session_statistics([
        {'success': True, 'collisions': 0, 'min_clearance_m': 0.3, 'time_s': 30.0,
         'total_rotation_deg': 0.0},
        {'success': False, 'collisions': 1, 'min_clearance_m': -0.01, 'time_s': 40.0,
         'total_rotation_deg': 0.0},
    ])
    assert stats['runs'] == 2 and stats['successes'] == 1
    assert stats['success_rate_percent'] == 50.0
    assert stats['collisions'] == 1
    assert stats['min_clearance_m'] == -0.01
    assert stats['mean_time_s'] == 30.0               # successful runs only


def test_beam_grazing_an_obstacle_edge_is_not_an_error():
    """A 1-degree beam whose centre just misses a pillar still correctly reports it."""
    pillar = Obstacle('p', 'cylinder', 2.0, 0.0, radius=0.2)
    ev = RunEvaluator([pillar], robot_radius=0.2)
    ev.add_pose(0.0, 0.0, 0.0, 0.0)
    edge = math.asin(0.2 / 2.0)                       # the silhouette ends at 5.74 deg
    scan = np.full(360, np.inf)
    inside = np.abs(ANGLES) < edge + math.radians(0.45)
    scan[inside] = 2.0 * np.cos(ANGLES[inside]) - np.sqrt(
        np.maximum(0.04 - (2.0 * np.sin(ANGLES[inside])) ** 2, 0.0))
    ev.add_scan(0.0, ANGLES, scan, range_max=6.0)
    assert ev._phantoms == 0
    assert ev.vision_accuracy()['vision_range_mae_m'] < 0.01
