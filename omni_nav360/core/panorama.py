"""
Equirectangular (360-degree) panorama geometry and multi-camera stitching.

Conventions
-----------
Rig frame: x forward, y left, z up (REP-103), origin in the common optical
centre of all rig cameras.

Panorama pixel ``(u, v)`` of a ``W x H`` image:

* column ``u`` encodes the azimuth ``psi`` (counter-clockwise from the robot
  front).  The image centre column looks forward, the left edge looks
  backwards and, like in any panorama viewer, the left half of the image
  shows the robot's left side:  ``psi = pi - (u + 0.5) * 2 pi / W``.
* row ``v`` encodes the elevation (angle above the horizontal plane):
  ``el = el_max - (v + 0.5) * dpix`` with the same angular pixel size
  ``dpix = 2 pi / W`` as in the horizontal direction.
"""

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

import cv2
import numpy as np


@dataclass
class EquirectSpec:
    """Size and vertical extent of an equirectangular panorama."""

    width: int = 1440
    el_max: float = math.radians(15.0)
    el_min: float = math.radians(-75.0)

    @property
    def pixel_angle(self) -> float:
        return 2.0 * math.pi / self.width

    @property
    def height(self) -> int:
        return int(round((self.el_max - self.el_min) / self.pixel_angle))

    # --- pixel <-> angle ------------------------------------------------
    def azimuth(self, u):
        return math.pi - (np.asarray(u, dtype=float) + 0.5) * self.pixel_angle

    def elevation(self, v):
        return self.el_max - (np.asarray(v, dtype=float) + 0.5) * self.pixel_angle

    def column(self, psi):
        """Continuous column coordinate of an azimuth (wrapped to [0, W))."""
        u = (math.pi - np.asarray(psi, dtype=float)) / self.pixel_angle - 0.5
        return np.mod(u + 0.5, self.width) - 0.5

    def row(self, el):
        return (self.el_max - np.asarray(el, dtype=float)) / self.pixel_angle - 0.5

    def ray_grid(self) -> np.ndarray:
        """Return unit viewing rays (H x W x 3) in the rig frame for every pixel."""
        u = np.arange(self.width)
        v = np.arange(self.height)
        psi = self.azimuth(u)[None, :]
        el = self.elevation(v)[:, None]
        cos_el = np.cos(el)
        return np.stack(np.broadcast_arrays(cos_el * np.cos(psi), cos_el * np.sin(psi),
                                            np.sin(el)), axis=-1)


@dataclass
class PinholeCamera:
    """
    Describe one calibrated pinhole camera of the rig.

    ``rotation`` maps vectors from the rig frame into the camera *optical*
    frame (z forward, x right, y down), i.e. ``d_cam = rotation @ d_rig``.
    """

    name: str
    K: np.ndarray
    width: int
    height: int
    rotation: np.ndarray

    def project(self, rays_rig: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Project rig rays; returns (u, v, cos_to_axis) with NaN where invisible."""
        d = rays_rig @ self.rotation.T
        z = d[..., 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.K[0, 0] * d[..., 0] / z + self.K[0, 2]
            v = self.K[1, 1] * d[..., 1] / z + self.K[1, 2]
        valid = (z > 1e-6) & (u >= 0.0) & (u <= self.width - 1.001) & \
                (v >= 0.0) & (v <= self.height - 1.001)
        cos_axis = z / np.linalg.norm(d, axis=-1)
        return (np.where(valid, u, np.nan), np.where(valid, v, np.nan),
                np.where(valid, cos_axis, -np.inf))


def rotation_from_quaternion(x: float, y: float, z: float, w: float) -> np.ndarray:
    """3x3 rotation matrix of a unit quaternion."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class PanoramaStitcher:
    """
    Builds an equirectangular panorama from N calibrated pinhole cameras.

    For every panorama pixel the viewing ray is projected into all cameras and
    the camera that sees it closest to its optical axis (least distortion) is
    selected.  The resulting lookup tables are computed once, after which each
    frame costs a single ``cv2.remap`` on the horizontally concatenated input
    images ("atlas").
    """

    def __init__(self, spec: EquirectSpec, cameras: Sequence[PinholeCamera]):
        self.spec = spec
        self.cameras: List[PinholeCamera] = list(cameras)
        rays = spec.ray_grid()
        best = np.full((spec.height, spec.width), -np.inf)
        map_x = np.full((spec.height, spec.width), -1.0, dtype=np.float32)
        map_y = np.full((spec.height, spec.width), -1.0, dtype=np.float32)
        source = np.full((spec.height, spec.width), -1, dtype=np.int16)
        x_offset = 0
        for idx, cam in enumerate(self.cameras):
            u, v, score = cam.project(rays)
            better = score > best
            best = np.where(better, score, best)
            map_x = np.where(better, u + x_offset, map_x).astype(np.float32)
            map_y = np.where(better, v, map_y).astype(np.float32)
            source[better] = idx
            x_offset += cam.width
        self.map_x, self.map_y = cv2.convertMaps(map_x, map_y, cv2.CV_16SC2)
        self.source = source
        self.coverage = source >= 0

    def coverage_ratio(self) -> float:
        return float(self.coverage.mean())

    def stitch(self, images: Sequence[np.ndarray]) -> np.ndarray:
        atlas = np.hstack(images)
        return cv2.remap(atlas, self.map_x, self.map_y, interpolation=cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)
