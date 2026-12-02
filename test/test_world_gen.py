"""Tests of the random world generator."""

import math
import os
import xml.etree.ElementTree as ET

import numpy as np
from omni_nav360.core.geometry import (min_signed_distance, Obstacle, raycast_ranges,
                                       signed_distance, world_file_base, WorldDescription)
from omni_nav360.core.scenes import get_scene, PARKING_DEPTH
from omni_nav360.core.world_gen import (generate_world, main, model_poses, parquet_texture,
                                        reference_path, world_to_sdf)
import pytest
import yaml


def test_same_seed_same_world():
    a, b = generate_world(3), generate_world(3)
    assert [o.to_dict() for o in a.obstacles] == [o.to_dict() for o in b.obstacles]
    assert a.start_yaw == b.start_yaw
    c = generate_world(4)
    assert [o.to_dict() for o in a.obstacles] != [o.to_dict() for o in c.obstacles]


@pytest.mark.parametrize('scene, count', [('room', 34), ('blocks', 44)])
@pytest.mark.parametrize('seed', [1, 2, 3, 11, 42])
def test_world_is_traversable_and_challenging(scene, count, seed):
    w = generate_world(seed, scene=scene)
    assert w.scene == scene and len(w.placements) == count
    # start / goal areas are free
    for p in (w.start, w.goal):
        assert float(min_signed_distance(w.obstacles, *p)) > 1.0
    # a collision-free route exists ...
    assert reference_path(w, 0.22) is not None
    # ... but the straight line is blocked
    t = np.linspace(0, 1, 300)
    xs = w.start[0] + t * (w.goal[0] - w.start[0])
    ys = w.start[1] + t * (w.goal[1] - w.start[1])
    assert np.min(min_signed_distance(w.obstacles, xs, ys)) < 0.22


def test_start_heading_is_random_unless_given():
    headings = {round(generate_world(s).start_yaw, 3) for s in range(1, 6)}
    assert len(headings) == 5
    assert generate_world(1, start_yaw=1.25).start_yaw == 1.25


def test_every_pool_piece_has_a_pose_and_unused_ones_are_parked():
    w = generate_world(5)
    poses = model_poses(w)
    assert len(poses) == len(get_scene('room').pieces)
    used = {p.name for p in w.placements}
    for name, _x, _y, z, _yaw in poses:
        assert (z == 0.0) == (name in used)
        assert z in (0.0, PARKING_DEPTH)


def test_command_line_writes_the_files_the_launch_file_reads(tmp_path):
    main(['--seed', '3', '--scene', 'blocks', '--start-yaw', '-1.25', '--start', '-7.8', '-4.2',
          '--out', str(tmp_path)])
    base = world_file_base(str(tmp_path), 'blocks', 3)
    with open(base + '.yaml') as f:
        desc = yaml.safe_load(f)
    assert os.path.isfile(base + '.sdf')
    assert desc['scene'] == 'blocks' and desc['start_yaw'] == -1.25
    assert desc['num_obstacles'] == 44 and desc['start'] == [-7.8, -4.2]


def test_description_roundtrip():
    w = generate_world(9)
    again = WorldDescription.from_dict(w.to_dict())
    assert again.scene == w.scene and again.start_yaw == pytest.approx(w.start_yaw, abs=1e-4)
    assert [o.name for o in again.obstacles] == [o.name for o in w.obstacles]
    assert len(again.placements) == len(w.placements)


def test_signed_distance_of_rotated_box():
    box = Obstacle('b', 'box', 1.0, 0.0, yaw=math.pi / 2, size_x=2.0, size_y=0.5)
    assert float(signed_distance(box, 1.0, 0.0)) == pytest.approx(-0.25)
    assert float(signed_distance(box, 1.0, 2.0)) == pytest.approx(1.0)   # long side along y
    assert float(signed_distance(box, 2.0, 0.0)) == pytest.approx(0.75)


def test_sdf_is_well_formed():
    w = generate_world(5)
    root = ET.fromstring(world_to_sdf(w))
    names = {m.get('name') for m in root.iter('model')}
    assert {p.name for p in get_scene('room').pieces} <= names      # the whole pool
    assert {'ground_plane', 'start_marker', 'goal_marker', 'wall_north'} <= names


def test_parquet_texture_is_a_slightly_varied_wood_colour():
    img = parquet_texture(2.0, 1.0, (0.70, 0.55, 0.38), px_per_m=100)
    assert img.shape == (100, 200, 3)
    mean = img.reshape(-1, 3).mean(axis=0) / 255.0            # BGR
    assert mean[2] > mean[1] > mean[0]                        # warm colour: R > G > B
    assert 2.0 < img.std() < 60.0                             # planks differ, but only a bit


def test_raycast_matches_analytic_distance():
    cyl = Obstacle('c', 'cylinder', 3.0, 0.0, radius=0.5)
    angles = np.array([0.0, np.pi / 2, np.pi])
    r = raycast_ranges([cyl], 0.0, 0.0, 0.0, angles, 6.0)
    assert r[0] == pytest.approx(2.5, abs=2e-3)
    assert np.isinf(r[1]) and np.isinf(r[2])
    # the same ray expressed with a robot heading of +90 deg
    r2 = raycast_ranges([cyl], 0.0, 0.0, np.pi / 2, np.array([-np.pi / 2]), 6.0)
    assert r2[0] == pytest.approx(2.5, abs=2e-3)
