"""Tests of the visual sonar (floor segmentation + inverse perspective ranging)."""

import math

import numpy as np
from omni_nav360.core.floor_vision import (BirdsEyeView, cluster_scan, VisualSonar,
                                           VisualSonarParams)
from omni_nav360.core.panorama import EquirectSpec
import pytest

FLOOR = (158, 158, 158)          # BGR grey
OBSTACLE = (40, 40, 200)         # BGR red


def synthetic_panorama(spec, params, obstacles):
    """Grey floor + obstacles given as (psi_from, psi_to, distance) standing on it."""
    pano = np.full((spec.height, spec.width, 3), FLOOR, np.uint8)
    pano[:int(spec.row(0.0))] = (230, 200, 170)                  # sky above the horizon
    for psi0, psi1, dist in obstacles:
        el_foot = -math.atan2(params.camera_height, dist)
        v_foot = int(math.floor(spec.row(el_foot)))
        cols = np.arange(spec.width)
        psi = spec.azimuth(cols)
        sel = cols[(psi >= psi0) & (psi <= psi1)]
        pano[:v_foot + 1, sel] = OBSTACLE
    return pano


@pytest.fixture
def sonar():
    return VisualSonar(EquirectSpec(), VisualSonarParams())


def test_free_floor_gives_no_detection(sonar):
    pano = synthetic_panorama(sonar.spec, sonar.p, [])
    ranges, *_ = sonar.process(pano)
    assert np.all(np.isinf(ranges))


@pytest.mark.parametrize('dist', [0.6, 1.0, 2.0, 3.5])
def test_range_of_obstacle_foot(sonar, dist):
    pano = synthetic_panorama(sonar.spec, sonar.p, [(math.radians(20), math.radians(50), dist)])
    ranges, *_ = sonar.process(pano)
    beams = (sonar.beam_angles > math.radians(25)) & (sonar.beam_angles < math.radians(45))
    # one panorama row of quantisation: d(d)/d(el) = (h^2 + d^2) / h
    tol = (sonar.p.camera_height ** 2 + dist ** 2) / sonar.p.camera_height \
        * sonar.spec.pixel_angle * 1.5
    assert np.allclose(ranges[beams], dist, atol=tol)
    far = (sonar.beam_angles < math.radians(10)) | (sonar.beam_angles > math.radians(60))
    assert np.all(np.isinf(ranges[far]))


def test_detection_works_in_every_direction(sonar):
    """The 360-degree property: an obstacle behind the robot is found as well."""
    pano = synthetic_panorama(sonar.spec, sonar.p, [(math.pi - 0.3, math.pi, 1.5),
                                                    (-math.pi, -math.pi + 0.3, 1.5)])
    ranges, *_ = sonar.process(pano)
    behind = np.abs(np.abs(sonar.beam_angles) - math.pi) < 0.2
    assert np.allclose(ranges[behind], 1.5, atol=0.05)


def test_blind_range_is_close_to_the_body(sonar):
    assert sonar.p.body_radius < sonar.blind_range < 0.4


def test_own_body_is_never_scanned(sonar):
    """The rows that can see the robot body lie below the scanned band."""
    p = sonar.p
    el_body_edge = -math.atan2(p.camera_height - p.body_height, p.body_radius)
    assert sonar.v_bottom <= math.floor(sonar.spec.row(el_body_edge))
    # a white body rim painted there must not create any detection
    pano = synthetic_panorama(sonar.spec, p, [])
    pano[int(sonar.spec.row(el_body_edge)):] = (250, 250, 250)
    ranges, *_ = sonar.process(pano)
    assert np.all(np.isinf(ranges))


def test_birdseye_maps_floor_points_consistently():
    spec = EquirectSpec()
    bev = BirdsEyeView(spec, 0.75, size_px=200, half_extent=2.0)
    col, row = bev.to_pixel(1.0, 0.5)
    psi = spec.azimuth(bev.map_x[int(row), int(col)] - 0.0)
    assert float(psi) == pytest.approx(math.atan2(0.5, 1.0), abs=0.02)


def test_cluster_scan_splits_on_range_jumps_and_wraps_around():
    r = np.full(360, np.inf)
    r[10:20] = 2.0
    r[20:30] = 4.0            # jump -> separate obstacle
    r[355:] = 1.0             # wraps around the +-pi seam ...
    r[:3] = 1.0               # ... and belongs to one cluster
    clusters = cluster_scan(r)
    sizes = sorted(len(c) for c in clusters)
    assert sizes == [8, 10, 10]
