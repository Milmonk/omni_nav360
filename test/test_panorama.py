"""Tests of the equirectangular geometry and the multi-camera stitching."""

import math

import numpy as np
from omni_nav360.core.panorama import (EquirectSpec, PanoramaStitcher, PinholeCamera,
                                       rotation_from_quaternion)
import pytest


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def robot_rig(hfov_deg=110.0, size=480, pitch_deg=25.0):
    """Build the rig of urdf/omni_robot.urdf.xacro (link -> optical: rpy(-pi/2, 0, -pi/2))."""
    f = (size / 2) / math.tan(math.radians(hfov_deg) / 2)
    K = np.array([[f, 0, size / 2], [0, f, size / 2], [0, 0, 1]])
    link_to_optical = rz(-math.pi / 2) @ rx(-math.pi / 2)
    cams = []
    for name, yaw in (('front', 0.0), ('left', math.pi / 2), ('back', math.pi),
                      ('right', -math.pi / 2)):
        r_rig_cam = rz(yaw) @ ry(math.radians(pitch_deg)) @ link_to_optical
        cams.append(PinholeCamera(name, K, size, size, r_rig_cam.T))
    return cams


def test_pixel_angle_roundtrip():
    spec = EquirectSpec()
    u = np.arange(0, spec.width, 37)
    assert np.allclose(spec.column(spec.azimuth(u)), u)
    v = np.arange(0, spec.height, 11)
    assert np.allclose(spec.row(spec.elevation(v)), v)


def test_panorama_orientation_convention():
    spec = EquirectSpec()
    assert spec.azimuth(spec.width / 2 - 0.5) == pytest.approx(0.0)          # centre = front
    assert spec.azimuth(spec.width / 4 - 0.5) == pytest.approx(math.pi / 2)  # left half = left
    assert spec.height == 360


def test_quaternion_rotation():
    r = rotation_from_quaternion(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert np.allclose(r @ [1, 0, 0], [0, 1, 0])


def test_rig_covers_full_panorama():
    stitcher = PanoramaStitcher(EquirectSpec(), robot_rig())
    assert stitcher.coverage_ratio() == pytest.approx(1.0)


def test_each_direction_comes_from_the_right_camera():
    spec = EquirectSpec()
    cams = robot_rig()
    stitcher = PanoramaStitcher(spec, cams)
    colours = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0)]
    images = [np.full((c.height, c.width, 3), col, np.uint8) for c, col in zip(cams, colours)]
    pano = stitcher.stitch(images)
    row = int(spec.row(math.radians(-20)))
    for psi, col in zip((0.0, math.pi / 2, math.pi - 0.01, -math.pi / 2), colours):
        assert tuple(pano[row, int(spec.column(psi))]) == col


def test_projection_of_optical_axis_hits_principal_point():
    cam = robot_rig()[0]                     # front camera, pitched down by 25 deg
    el = math.radians(-25.0)
    ray = np.array([[math.cos(el), 0.0, math.sin(el)]])
    u, v, cos_axis = cam.project(ray)
    assert u[0] == pytest.approx(240.0, abs=1e-6)
    assert v[0] == pytest.approx(240.0, abs=1e-6)
    assert cos_axis[0] == pytest.approx(1.0)
