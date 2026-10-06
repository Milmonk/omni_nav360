"""Tests of the scene pools (furniture / blocks)."""

import math

import numpy as np
from omni_nav360.core.geometry import min_signed_distance
from omni_nav360.core.scenes import get_scene, SCENE_NAMES
import pytest

CAMERA_HEIGHT = 0.75


def bottom(part):
    half = {'box': part.size[-1] / 2, 'cylinder': part.size[-1] / 2, 'sphere': part.size[0]}
    return part.xyz[2] - half[part.shape]


def outline(part, n=24):
    """Points on the horizontal outline of a part (piece frame)."""
    if part.shape == 'box':
        hx, hy = part.size[0] / 2, part.size[1] / 2
        pts = [(sx * hx, sy * hy) for sx in (-1, 1) for sy in (-1, 1)]
    else:
        r = part.size[0]
        pts = [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n))
               for k in range(n)]
    return np.array(pts) + np.array(part.xyz[:2])


@pytest.mark.parametrize('name', SCENE_NAMES)
def test_pool_is_deterministic_and_names_are_unique(name):
    a, b = get_scene(name), get_scene(name)
    assert [p.name for p in a.pieces] == [p.name for p in b.pieces]
    assert len({p.name for p in a.pieces}) == len(a.pieces)
    assert a.default_count <= len(a.pieces)


def test_unknown_scene_is_rejected():
    with pytest.raises(ValueError):
        get_scene('moon')


@pytest.mark.parametrize('name', SCENE_NAMES)
def test_nothing_overhangs_the_footprint_below_the_camera(name):
    """The visual sonar ranges the foot of an obstacle, so low overhangs are forbidden."""
    for piece in get_scene(name).pieces:
        for part in piece.parts:
            if bottom(part) < CAMERA_HEIGHT + 0.05:
                pts = outline(part)
                inside = min_signed_distance(piece.footprint, pts[:, 0], pts[:, 1])
                assert np.all(inside <= 1e-6), (piece.name, part)


def test_world_footprint_follows_the_pose():
    sofa = get_scene('room').by_name['sofa_1']
    (fp,) = sofa.world_footprint(2.0, -1.0, math.pi / 2)
    assert (fp.x, fp.y) == pytest.approx((2.0, -1.0))
    assert fp.yaw == pytest.approx(math.pi / 2)
    assert (fp.size_x, fp.size_y) == (2.0, 0.9)
