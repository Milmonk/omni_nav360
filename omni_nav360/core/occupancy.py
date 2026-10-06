"""
Probabilistic occupancy mapping (log-odds) from 360-degree range scans.

Each scan beam lowers the log-odds of the cells it passes through (free
space) and raises the log-odds of the cell where it ends on an obstacle.
Beams without a detection clear free space up to ``trusted_range`` only, since
the accuracy of monocular ranging decreases with distance.  Log-odds are
clamped so that the map can still react to changes.
"""

import math
from typing import Tuple

import numpy as np

from omni_nav360.core.planning import GridSpec


class LogOddsGrid:
    def __init__(self, spec: GridSpec, l_occupied: float = 0.9, l_free: float = -0.35,
                 l_min: float = -2.0, l_max: float = 3.5):
        self.spec = spec
        self.l_occupied = l_occupied
        self.l_free = l_free
        self.l_min = l_min
        self.l_max = l_max
        self.log_odds = np.zeros((spec.height, spec.width), dtype=np.float32)
        self.observed = np.zeros((spec.height, spec.width), dtype=bool)

    def _cells(self, xs: np.ndarray, ys: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        cols = np.floor((xs - self.spec.origin_x) / self.spec.resolution).astype(np.int64)
        rows = np.floor((ys - self.spec.origin_y) / self.spec.resolution).astype(np.int64)
        inside = (cols >= 0) & (cols < self.spec.width) & (rows >= 0) & (rows < self.spec.height)
        return rows[inside] * self.spec.width + cols[inside], inside

    def integrate_scan(self, pose: Tuple[float, float, float], angles: np.ndarray,
                       ranges: np.ndarray, trusted_range: float) -> None:
        """Fuse one scan taken at ``pose = (x, y, yaw)`` (map frame)."""
        x0, y0, yaw = pose
        angles = np.asarray(angles, dtype=float) + yaw
        ranges = np.asarray(ranges, dtype=float)
        hit = np.isfinite(ranges) & (ranges <= trusted_range)
        free_len = np.where(hit, ranges, trusted_range)
        free_len = np.where(np.isfinite(free_len), free_len, trusted_range)

        step = 0.5 * self.spec.resolution
        t = np.arange(0.0, trusted_range, step)
        cos_a, sin_a = np.cos(angles), np.sin(angles)
        # stop the free-space ray half a cell before the obstacle foot
        valid = t[None, :] < (free_len[:, None] - self.spec.resolution)
        xs = (x0 + t[None, :] * cos_a[:, None])[valid]
        ys = (y0 + t[None, :] * sin_a[:, None])[valid]
        free_idx, _ = self._cells(xs, ys)

        hx = x0 + ranges[hit] * cos_a[hit]
        hy = y0 + ranges[hit] * sin_a[hit]
        hit_idx, _ = self._cells(hx, hy)
        hit_idx = np.unique(hit_idx)
        free_idx = np.setdiff1d(np.unique(free_idx), hit_idx, assume_unique=True)

        flat = self.log_odds.ravel()
        flat[free_idx] += self.l_free
        flat[hit_idx] += self.l_occupied
        np.clip(flat, self.l_min, self.l_max, out=flat)
        obs = self.observed.ravel()
        obs[free_idx] = True
        obs[hit_idx] = True

    def probability(self) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-self.log_odds))

    def to_occupancy_data(self) -> np.ndarray:
        """int8 values for nav_msgs/OccupancyGrid (-1 unknown, 0..100)."""
        data = np.rint(self.probability() * 100.0).astype(np.int8)
        data[~self.observed] = -1
        return data


def grid_for_arena(length: float, width: float, resolution: float, margin: float = 1.0
                   ) -> GridSpec:
    """Grid covering a centred ``length x width`` area plus a margin."""
    return GridSpec(-length / 2 - margin, -width / 2 - margin, resolution,
                    int(math.ceil((length + 2 * margin) / resolution)),
                    int(math.ceil((width + 2 * margin) / resolution)))
