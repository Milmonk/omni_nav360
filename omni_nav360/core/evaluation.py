"""
Ground-truth evaluation of one navigation run (the "referee").

The evaluator knows the true obstacle footprints and receives the true robot
poses and the scans produced by the vision.  It measures

* collisions and the real minimum clearance of the robot footprint,
* travelled distance, speed and total heading change,
* the accuracy of the 360-degree vision (scan vs. exact ray-cast distances).

It is independent of ROS, so it can be unit-tested and reused.
"""

from collections import deque
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from omni_nav360.core.geometry import min_signed_distance, Obstacle, raycast_ranges


class RunEvaluator:

    def __init__(self, obstacles: Sequence[Obstacle], robot_radius: float,
                 vision_period: float = 1.0):
        self.obstacles = list(obstacles)
        self.robot_radius = robot_radius
        self.vision_period = vision_period
        self.poses = deque(maxlen=250)              # (stamp, x, y, yaw), a few seconds
        self.track: List[Tuple[float, float]] = []
        self.last: Optional[Tuple[float, float, float, float]] = None
        self.distance = 0.0
        self.rotation = 0.0
        self.max_speed = 0.0
        self._speed = 0.0
        self.min_clearance = math.inf
        self.min_clearance_at: Optional[Tuple[float, float]] = None
        self.collisions = 0
        self._in_collision = False
        self._last_vision = -math.inf
        self._range_errors: List[Tuple[float, float]] = []      # (true range, error)
        self._detect_total = self._detect_found = 0
        self._seen_total = self._phantoms = 0
        self.phantom_points: List[Tuple[float, float]] = []     # world xy of false detections

    # ------------------------------------------------------------------ input
    def add_pose(self, stamp: float, x: float, y: float, yaw: float) -> Optional[float]:
        """
        Add a true robot pose.

        Returns the penetration depth [m] when a *new* collision starts, else ``None``.
        """
        if self.last is not None:
            t0, x0, y0, yaw0 = self.last
            step = math.hypot(x - x0, y - y0)
            self.distance += step
            self.rotation += abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
            if stamp - t0 > 1e-3:
                self._speed = 0.8 * self._speed + 0.2 * step / (stamp - t0)
                self.max_speed = max(self.max_speed, self._speed)
        self.last = (stamp, x, y, yaw)
        self.poses.append(self.last)
        self.track.append((x, y))

        new_collision = None
        if self.obstacles:
            clearance = float(min_signed_distance(self.obstacles, x, y)) - self.robot_radius
            if clearance < self.min_clearance:
                self.min_clearance = clearance
                self.min_clearance_at = (round(x, 2), round(y, 2))
            if clearance < 0.0 and not self._in_collision:
                self.collisions += 1
                new_collision = -clearance
            self._in_collision = clearance < 0.0
        return new_collision

    def add_scan(self, stamp: float, angles: np.ndarray, ranges: np.ndarray,
                 range_max: float) -> None:
        """
        Compare a vision scan with exact distances (at most once per ``vision_period``).

        A scan beam is not a line but a wedge as wide as the angular step and it
        reports the nearest obstacle inside the wedge.  The truth is therefore
        ray-cast at the centre and at both edges of every beam; the beam is
        compared with the best matching of the three (otherwise every beam that
        grazes the edge of an obstacle would count as an error).
        """
        if not self.obstacles or not self.poses or stamp - self._last_vision < self.vision_period:
            return
        self._last_vision = stamp
        _, x, y, yaw = min(self.poses, key=lambda p: abs(p[0] - stamp))
        vision = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        half = 0.5 * abs(angles[1] - angles[0]) if len(angles) > 1 else 0.0
        truths = np.stack([raycast_ranges(self.obstacles, x, y, yaw, angles + off,
                                          range_max + 1.0) for off in (-half, 0.0, half)])
        nearest = truths.min(axis=0)
        with np.errstate(invalid='ignore'):
            mismatch = np.where(np.isfinite(truths), np.abs(truths - vision[None, :]), np.inf)
        truth = np.take_along_axis(truths, mismatch.argmin(axis=0)[None, :], axis=0)[0]
        near = np.isfinite(truths[1]) & (truths[1] < range_max - 0.5)   # centre ray hits
        both = near & np.isfinite(vision) & np.isfinite(truth)
        self._range_errors.extend(zip(truth[both], vision[both] - truth[both]))
        self._detect_total += int(near.sum())
        self._detect_found += int((near & np.isfinite(vision)).sum())
        seen = np.isfinite(vision)
        phantom = seen & ~(nearest < vision + 0.3)      # something seen where nothing is
        self._seen_total += int(seen.sum())
        self._phantoms += int(phantom.sum())
        theta = np.asarray(angles)[phantom] + yaw
        self.phantom_points.extend(zip(x + vision[phantom] * np.cos(theta),
                                       y + vision[phantom] * np.sin(theta)))

    # ----------------------------------------------------------------- output
    def vision_accuracy(self) -> Dict:
        if not self._range_errors:
            return {}
        err = np.asarray(self._range_errors)
        abs_err = np.abs(err[:, 1])
        by_range = {}
        for lo, hi in ((0.0, 2.0), (2.0, 4.0), (4.0, 6.0)):
            sel = (err[:, 0] >= lo) & (err[:, 0] < hi)
            if sel.any():
                by_range[f'{lo:.0f}-{hi:.0f}m'] = round(float(abs_err[sel].mean()), 3)
        return {
            'vision_range_mae_m': round(float(abs_err.mean()), 3),
            'vision_range_p95_m': round(float(np.percentile(abs_err, 95)), 3),
            'vision_range_bias_m': round(float(err[:, 1].mean()), 3),
            'vision_mae_by_range_m': by_range,
            'vision_detection_rate': round(self._detect_found / max(1, self._detect_total), 4),
            'vision_phantom_rate': round(self._phantoms / max(1, self._seen_total), 4),
            'vision_samples': int(len(err)),
        }

    def summary(self, duration: float, reference_length: Optional[float] = None) -> Dict:
        return {
            'collisions': self.collisions,
            'min_clearance_m': round(self.min_clearance, 3) if math.isfinite(
                self.min_clearance) else None,
            'min_clearance_at': self.min_clearance_at,
            'time_s': round(duration, 2),
            'distance_m': round(self.distance, 3),
            'mean_speed_mps': round(self.distance / duration, 3) if duration > 0 else None,
            'max_speed_mps': round(self.max_speed, 3),
            'reference_path_m': reference_length,
            'path_efficiency': round(reference_length / self.distance, 3)
            if reference_length and self.distance > 0 else None,
            'total_rotation_deg': round(math.degrees(self.rotation), 2),
            **self.vision_accuracy(),
        }


def session_statistics(results: Sequence[Dict]) -> Dict:
    """Aggregate the per-run results of a session."""
    ok = [r for r in results if r.get('success')]
    measured = [r for r in results if r.get('min_clearance_m') is not None]

    def mean(key, rows):
        values = [r[key] for r in rows if r.get(key) is not None]
        return round(sum(values) / len(values), 3) if values else None

    return {
        'runs': len(results),
        'successes': len(ok),
        'success_rate_percent': round(100.0 * len(ok) / max(1, len(results)), 1),
        'collisions': sum(r.get('collisions') or 0 for r in results),
        'min_clearance_m': min((r['min_clearance_m'] for r in measured), default=None),
        'mean_min_clearance_m': mean('min_clearance_m', measured),
        'mean_time_s': mean('time_s', ok),
        'mean_path_efficiency': mean('path_efficiency', ok),
        'mean_speed_mps': mean('mean_speed_mps', ok),
        'mean_final_error_m': mean('final_error_m', ok),
        'max_total_rotation_deg': max((r.get('total_rotation_deg') or 0.0 for r in results),
                                      default=None),
        'vision_range_mae_m': mean('vision_range_mae_m', measured),
        'vision_detection_rate': mean('vision_detection_rate', measured),
        'vision_phantom_rate': mean('vision_phantom_rate', measured),
    }
