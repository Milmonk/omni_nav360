"""
Holonomic path following with a 360-degree reactive safety filter.

Because the base is holonomic and the camera sees in every direction, the
robot never has to turn to look where it goes: it translates in any
direction while keeping its heading.  The controller therefore works purely
with 2D velocity vectors:

1. **Pure pursuit** - the reference velocity points to a look-ahead point on
   the global path; speed is reduced near the goal and in tight turns.
2. **Repulsion** - obstacle points of the current 360-degree scan closer than
   the influence distance add a small velocity pushing away from them.
3. **Braking corridor** - obstacle points inside the corridor swept by the
   robot footprint along the motion direction limit the speed such that the
   robot can always stop in front of them (v <= sqrt(2 a d)).
4. **Hard constraint** - for obstacles closer than the stop distance every
   velocity component pointing towards them is removed.

Steps 2-4 work for *any* direction of motion (forward, sideways, backwards)
because the scan covers the full circle - this is the core benefit of the
360-degree camera.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, Optional, Tuple

import numpy as np


@dataclass
class ControllerParams:
    max_speed: float = 0.5               # [m/s]
    max_accel: float = 0.8               # [m/s^2]
    lookahead: float = 0.6               # [m]
    goal_tolerance: float = 0.12         # [m]
    approach_gain: float = 0.9           # speed = gain * distance near the goal
    robot_radius: float = 0.22           # [m]
    stop_distance: float = 0.10          # clearance kept in front of obstacles [m]
    influence_distance: float = 0.45     # clearance where repulsion starts [m]
    repulsion_gain: float = 0.06
    brake_decel: float = 0.6             # deceleration used for the braking bound [m/s^2]
    corridor_margin: float = 0.06        # extra half-width of the braking corridor [m]


@dataclass
class SafetyReport:
    min_clearance: float = math.inf
    speed_limit: float = math.inf
    repulsion: np.ndarray = field(default_factory=lambda: np.zeros(2))
    constrained: bool = False


def lookahead_point(path: np.ndarray, position: np.ndarray, lookahead: float
                    ) -> Tuple[np.ndarray, int, float]:
    """
    Pure-pursuit target on a polyline.

    Returns ``(target, closest_index, remaining_length)``.
    """
    d = np.linalg.norm(path - position, axis=1)
    closest = int(np.argmin(d))
    seg = np.linalg.norm(np.diff(path[closest:], axis=0), axis=1)
    remaining = float(d[closest] + seg.sum())
    target = path[-1]
    for i in range(closest, len(path)):
        if d[i] >= lookahead:
            target = path[i]
            break
    return target, closest, remaining


def reference_velocity(path: np.ndarray, position: np.ndarray, p: ControllerParams
                       ) -> Tuple[np.ndarray, np.ndarray, float]:
    """Velocity (map frame) that follows the path; also returns target and distance-to-go."""
    target, _, remaining = lookahead_point(path, position, p.lookahead)
    direction = target - position
    norm = float(np.linalg.norm(direction))
    if norm < 1e-6:
        return np.zeros(2), target, remaining
    speed = min(p.max_speed, p.approach_gain * remaining)
    return direction / norm * speed, target, remaining


def safety_filter(v: np.ndarray, obstacles: np.ndarray, p: ControllerParams
                  ) -> Tuple[np.ndarray, SafetyReport]:
    """Make a body-frame velocity safe w.r.t. body-frame obstacle points (N x 2)."""
    report = SafetyReport()
    v = np.asarray(v, dtype=float).copy()
    if obstacles.size == 0:
        return v, report
    dist = np.linalg.norm(obstacles, axis=1)
    clearance = dist - p.robot_radius
    report.min_clearance = float(clearance.min())
    normals = obstacles / np.maximum(dist, 1e-6)[:, None]       # robot -> obstacle

    # (2) repulsion from close obstacles, all around the robot
    near = clearance < p.influence_distance
    if near.any():
        c = np.maximum(clearance[near], 0.02)
        mag = p.repulsion_gain * (1.0 / c - 1.0 / p.influence_distance)
        rep = -(normals[near] * mag[:, None]).sum(axis=0) / max(1, near.sum() / 6)
        rep_norm = np.linalg.norm(rep)
        if rep_norm > 0.5 * p.max_speed:
            rep *= 0.5 * p.max_speed / rep_norm
        report.repulsion = rep
        v = v + rep

    # (3) braking corridor along the motion direction
    speed = float(np.linalg.norm(v))
    if speed > p.max_speed:
        v *= p.max_speed / speed
        speed = p.max_speed
    if speed > 1e-6:
        u = v / speed
        along = obstacles @ u
        lateral = np.abs(obstacles[:, 0] * u[1] - obstacles[:, 1] * u[0])
        half_width = p.robot_radius + p.corridor_margin
        in_corridor = (along > 0.0) & (lateral < half_width)
        if in_corridor.any():
            # free travel until the footprint touches the obstacle point
            free = along[in_corridor] - np.sqrt(
                np.maximum(half_width ** 2 - lateral[in_corridor] ** 2, 0.0))
            travel = max(float(free.min()) - p.stop_distance, 0.0)
            limit = math.sqrt(2.0 * p.brake_decel * travel)
            report.speed_limit = limit
            if speed > limit:
                v *= limit / speed

    # (4) never move towards an obstacle that is already too close
    critical = np.where(clearance < p.stop_distance)[0]
    for i in critical[np.argsort(clearance[critical])][:8]:
        towards = float(v @ normals[i])
        if towards > 0.0:
            v -= towards * normals[i]
            report.constrained = True
    return v, report


def limit_acceleration(v_cmd: np.ndarray, v_prev: np.ndarray, max_accel: float, dt: float
                       ) -> np.ndarray:
    dv = v_cmd - v_prev
    max_dv = max_accel * dt
    n = float(np.linalg.norm(dv))
    if n > max_dv:
        dv *= max_dv / n
    return v_prev + dv


def rotate(v: np.ndarray, angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def scan_to_points(angles: np.ndarray, ranges: np.ndarray, max_range: Optional[float] = None
                   ) -> np.ndarray:
    ok = np.isfinite(ranges)
    if max_range is not None:
        ok &= ranges <= max_range
    return np.stack([ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])], axis=1)


def summarize(report: SafetyReport) -> Dict[str, float]:
    return {'min_clearance': report.min_clearance, 'speed_limit': report.speed_limit,
            'constrained': float(report.constrained)}
