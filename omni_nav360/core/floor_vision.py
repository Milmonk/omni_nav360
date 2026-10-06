"""
Monocular 360-degree obstacle detection ("visual sonar").

Principle
---------
The robot moves on a flat floor and the camera optical centre is at a known
height ``h`` above it.  Every panorama pixel below the horizon therefore
corresponds to exactly one floor point: a pixel at elevation ``el < 0`` sees
the floor at horizontal distance ``d = h / tan(-el)`` (inverse perspective
mapping).  Each panorama column is one azimuth, so the whole panorama is a
dense 360-degree fan of such rays.

1. **Floor segmentation** - every pixel is classified as *floor* or
   *non-floor* using an adaptive colour model of the floor in CIE-Lab space
   (chroma distance + lightness distance).  The model is initialised from a
   ring of floor directly around the robot and slowly adapts to lighting.
2. **Free-space scan** - in every column the image is scanned from the
   bottom (closest floor) upwards; the first run of non-floor pixels is the
   foot of the nearest obstacle in that direction.  Its elevation gives the
   metric distance.  The result is published as a 360-degree ``LaserScan``.

Obstacles of any shape/colour that differ from the floor are detected; they
only need to stand on the floor (true for all obstacles of a ground robot).
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import cv2
import numpy as np

from omni_nav360.core.panorama import EquirectSpec


@dataclass
class VisualSonarParams:
    camera_height: float = 0.75          # optical centre above the floor [m]
    body_radius: float = 0.22            # robot body seen at the panorama bottom
    body_height: float = 0.215
    self_mask_margin_deg: float = 1.5
    min_elevation_deg: float = 2.5       # rows closer to the horizon are ignored
    max_range: float = 6.0               # detections beyond are reported as +inf
    min_run: int = 4                     # obstacle must span N consecutive rows
    num_beams: int = 360
    chroma_threshold: float = 13.0       # Lab chroma distance to floor model
    lightness_threshold: float = 28.0    # Lab lightness distance to floor model
    learning_rate: float = 0.03          # floor model adaptation per frame
    reference_ring: Tuple[float, float] = (0.4, 0.9)   # floor ring for the model [m]


class FloorModel:
    """Adaptive floor colour model in CIE-Lab (L in 0..100, a/b in approx. -127..127)."""

    def __init__(self, chroma_threshold: float, lightness_threshold: float,
                 learning_rate: float):
        self.chroma_threshold = chroma_threshold
        self.lightness_threshold = lightness_threshold
        self.learning_rate = learning_rate
        self.mean: Optional[np.ndarray] = None

    def initialise(self, lab_pixels: np.ndarray) -> None:
        self.mean = np.median(lab_pixels.reshape(-1, 3), axis=0)

    def classify(self, lab: np.ndarray) -> np.ndarray:
        d_l = np.abs(lab[..., 0] - self.mean[0])
        d_c = np.hypot(lab[..., 1] - self.mean[1], lab[..., 2] - self.mean[2])
        return (d_c < self.chroma_threshold) & (d_l < self.lightness_threshold)

    def adapt(self, lab_pixels: np.ndarray) -> None:
        if lab_pixels.size == 0:
            return
        sample = np.median(lab_pixels.reshape(-1, 3), axis=0)
        self.mean = (1.0 - self.learning_rate) * self.mean + self.learning_rate * sample


class VisualSonar:
    """Turns an equirectangular panorama into a 360-degree range scan."""

    def __init__(self, spec: EquirectSpec, params: VisualSonarParams):
        self.spec = spec
        self.p = params
        h = params.camera_height
        d_pix = spec.pixel_angle

        # Rows that see the robot's own body are masked out.  The body edge is seen
        # at elevation -atan((h - body_height) / body_radius); the mask starts a
        # safety margin *above* it, i.e. at a less negative elevation.
        el_self = -math.atan2(h - params.body_height, params.body_radius) \
            + math.radians(params.self_mask_margin_deg)
        self.v_bottom = int(min(spec.height, math.floor(spec.row(el_self))))
        self.v_top = int(max(0, math.ceil(spec.row(-math.radians(params.min_elevation_deg)))))
        if self.v_bottom - self.v_top < params.min_run + 2:
            raise ValueError('Panorama does not contain enough rows below the horizon')

        # Distance of the floor point seen by the *lower* edge of every row.
        rows = np.arange(spec.height)
        el_lower = spec.el_max - (rows + 1.0) * d_pix
        with np.errstate(divide='ignore'):
            self.row_distance = np.where(el_lower < 0.0, h / np.tan(-el_lower), np.inf)
        self.blind_range = float(self.row_distance[self.v_bottom - 1])

        # Column -> beam index (beam 0 starts at angle -pi, counter-clockwise).
        self.beam_increment = 2.0 * math.pi / params.num_beams
        self.column_azimuth = spec.azimuth(np.arange(spec.width))
        self.beam_of_column = (np.floor((self.column_azimuth + math.pi) / self.beam_increment)
                               .astype(int) % params.num_beams)
        self.beam_angles = -math.pi + (np.arange(params.num_beams) + 0.5) * self.beam_increment

        r0, r1 = params.reference_ring
        ring_rows = np.where((self.row_distance >= r0) & (self.row_distance <= r1))[0]
        ring_rows = ring_rows[ring_rows < self.v_bottom]
        self.ring_rows = slice(int(ring_rows.min()), int(ring_rows.max()) + 1)

        self.floor = FloorModel(params.chroma_threshold, params.lightness_threshold,
                                params.learning_rate)
        self._open_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        self._close_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

    # ------------------------------------------------------------------ steps
    def segment(self, bgr: np.ndarray) -> np.ndarray:
        """Boolean obstacle mask (``True`` = not floor) of the whole panorama."""
        smooth = cv2.medianBlur(bgr, 3)
        lab = cv2.cvtColor(smooth.astype(np.float32) * (1.0 / 255.0), cv2.COLOR_BGR2Lab)
        ring = lab[self.ring_rows]
        if self.floor.mean is None:
            self.floor.initialise(ring)
        floor = self.floor.classify(lab)
        ring_floor = floor[self.ring_rows]
        if ring_floor.mean() > 0.5:      # adapt only when the ring is mostly floor
            self.floor.adapt(ring[ring_floor])
        obstacle = (~floor).astype(np.uint8)
        obstacle = cv2.morphologyEx(obstacle, cv2.MORPH_OPEN, self._open_kernel)
        obstacle = cv2.morphologyEx(obstacle, cv2.MORPH_CLOSE, self._close_kernel)
        return obstacle.astype(bool)

    def column_ranges(self, obstacle: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Distance to the nearest obstacle foot for every panorama column.

        Returns ``(ranges, hit_rows)``; ``inf`` / ``-1`` where the column is free
        up to ``max_range``.
        """
        band = obstacle[self.v_top:self.v_bottom][::-1]        # row 0 = closest
        run = band.copy()
        for k in range(1, self.p.min_run):
            run[:-k] &= band[k:]
            run[-k:] = False
        has_hit = run.any(axis=0)
        first = run.argmax(axis=0)
        hit_rows = np.where(has_hit, self.v_bottom - 1 - first, -1)
        ranges = np.where(has_hit, self.row_distance[np.clip(hit_rows, 0, None)], np.inf)
        ranges[ranges > self.p.max_range] = np.inf
        hit_rows[~np.isfinite(ranges)] = -1
        return ranges, hit_rows

    def beam_ranges(self, column_ranges: np.ndarray) -> np.ndarray:
        """Minimum range per scan beam (``num_beams`` beams over 360 deg)."""
        out = np.full(self.p.num_beams, np.inf)
        np.minimum.at(out, self.beam_of_column, column_ranges)
        return out

    def process(self, bgr: np.ndarray):
        obstacle = self.segment(bgr)
        col_ranges, hit_rows = self.column_ranges(obstacle)
        return self.beam_ranges(col_ranges), obstacle, col_ranges, hit_rows


class BirdsEyeView:
    """Virtual top-down camera computed from the panorama (inverse perspective map)."""

    def __init__(self, spec: EquirectSpec, camera_height: float, size_px: int = 480,
                 half_extent: float = 4.0, min_range: float = 0.0):
        self.size = size_px
        self.half_extent = half_extent
        self.resolution = 2.0 * half_extent / size_px
        idx = (np.arange(size_px) + 0.5) * self.resolution
        x = (half_extent - idx)[:, None] * np.ones((1, size_px))     # forward = up
        y = np.ones((size_px, 1)) * (half_extent - idx)[None, :]     # left = left
        dist = np.hypot(x, y)
        psi = np.arctan2(y, x)
        el = -np.arctan2(camera_height, np.maximum(dist, 1e-6))
        map_x = spec.column(psi).astype(np.float32)
        map_y = spec.row(el).astype(np.float32)
        invalid = (dist < min_range) | (map_y > spec.height - 1) | (map_y < 0)
        map_x[invalid] = -1
        map_y[invalid] = -1
        self.map_x, self.map_y = map_x, map_y

    def render(self, panorama: np.ndarray) -> np.ndarray:
        return cv2.remap(panorama, self.map_x, self.map_y, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=(40, 40, 40))

    def to_pixel(self, x, y) -> Tuple[np.ndarray, np.ndarray]:
        """Robot-frame metric coordinates -> BEV pixel (col, row)."""
        col = (self.half_extent - np.asarray(y)) / self.resolution
        row = (self.half_extent - np.asarray(x)) / self.resolution
        return col, row


def cluster_scan(ranges: np.ndarray, jump: float = 0.3, relative_jump: float = 0.08,
                 min_beams: int = 2) -> List[np.ndarray]:
    """
    Group neighbouring finite beams that belong to the same obstacle.

    Works on a circular scan: a segment wrapping around the +-pi seam is merged.
    """
    n = len(ranges)
    finite = np.isfinite(ranges)
    if not finite.any():
        return []
    breaks = np.zeros(n, dtype=bool)
    prev = np.roll(ranges, 1)
    both = finite & np.roll(finite, 1)
    breaks[~finite] = True
    with np.errstate(invalid='ignore'):
        breaks |= both & (np.abs(ranges - prev) > jump + relative_jump * np.minimum(ranges, prev))
    breaks |= finite & ~np.roll(finite, 1)
    if finite.all() and not breaks.any():
        return [np.arange(n)]
    start = int(np.argmax(breaks))            # begin at a break -> no seam issue
    order = np.roll(np.arange(n), -start)
    clusters, current = [], []
    for i in order:
        if breaks[i] and current:
            clusters.append(np.array(current))
            current = []
        if finite[i]:
            current.append(i)
    if current:
        clusters.append(np.array(current))
    return [c for c in clusters if len(c) >= min_beams]
