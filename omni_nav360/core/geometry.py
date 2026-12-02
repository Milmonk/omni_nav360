"""
Planar obstacle geometry shared by the world generator and the referee.

Every obstacle standing on the floor is described by its 2D footprint
(a circle or a rotated rectangle).  The functions below compute exact signed
distances between a point and such footprints, which is what the world
generator uses to verify that a random world is traversable and what the
referee (mission supervisor) uses to measure the real clearance of the robot.
"""

from dataclasses import asdict, dataclass, field
import math
import os
from typing import Dict, List, Sequence, Tuple

import numpy as np


@dataclass
class Obstacle:
    """Static obstacle footprint on the floor plane (world frame)."""

    name: str
    shape: str                      # 'cylinder' or 'box'
    x: float
    y: float
    yaw: float = 0.0
    radius: float = 0.0             # cylinder only
    size_x: float = 0.0             # box only
    size_y: float = 0.0             # box only
    height: float = 1.0
    color: Tuple[float, float, float] = (0.8, 0.2, 0.2)
    is_wall: bool = False

    def to_dict(self) -> Dict:
        d = asdict(self)
        d['color'] = [round(c, 4) for c in self.color]
        return d

    @staticmethod
    def from_dict(d: Dict) -> 'Obstacle':
        d = dict(d)
        d['color'] = tuple(d.get('color', (0.8, 0.2, 0.2)))
        return Obstacle(**d)

    def bounding_radius(self) -> float:
        if self.shape == 'cylinder':
            return self.radius
        return 0.5 * math.hypot(self.size_x, self.size_y)


def signed_distance(obstacle: Obstacle, px, py):
    """
    Signed distance from point(s) (px, py) to the obstacle footprint.

    Negative inside the footprint.  Works on scalars and numpy arrays.
    """
    px = np.asarray(px, dtype=float)
    py = np.asarray(py, dtype=float)
    dx = px - obstacle.x
    dy = py - obstacle.y
    if obstacle.shape == 'cylinder':
        return np.hypot(dx, dy) - obstacle.radius
    # Rotate the query point into the box frame.
    c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = np.abs(lx) - 0.5 * obstacle.size_x
    qy = np.abs(ly) - 0.5 * obstacle.size_y
    outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
    inside = np.minimum(np.maximum(qx, qy), 0.0)
    return outside + inside


def min_signed_distance(obstacles: Sequence[Obstacle], px, py):
    """Minimum signed distance to a set of obstacles (inf if the set is empty)."""
    px = np.asarray(px, dtype=float)
    result = np.full(px.shape, np.inf)
    for obs in obstacles:
        result = np.minimum(result, signed_distance(obs, px, py))
    return result


# Default arena and mission: start and goal in opposite corners, 1.2 m / 1.3 m from the walls.
DEFAULT_ARENA_SIZE = (18.0, 11.0)          # length (x) x width (y) [m]
DEFAULT_START = (-7.8, -4.2)
DEFAULT_GOAL = (7.8, 4.2)
ROBOT_SPAWN_Z = 0.01


def world_file_base(out_dir: str, scene: str, seed: int) -> str:
    """Path of a generated world without extension (``.sdf`` world, ``.yaml`` description)."""
    return os.path.join(out_dir, f'world_{scene}_seed{seed}')


@dataclass
class Arena:
    """Rectangular arena centred at the world origin."""

    length: float = DEFAULT_ARENA_SIZE[0]   # along world x [m]
    width: float = DEFAULT_ARENA_SIZE[1]    # along world y [m]
    wall_height: float = 1.0
    wall_thickness: float = 0.2
    wall_color: Tuple[float, float, float] = (0.22, 0.30, 0.48)

    def walls(self) -> List[Obstacle]:
        hl, hw, t = self.length / 2, self.width / 2, self.wall_thickness
        common = {'shape': 'box', 'height': self.wall_height,
                  'color': self.wall_color, 'is_wall': True}
        return [
            Obstacle('wall_north', x=0.0, y=hw + t / 2, size_x=self.length + 2 * t,
                     size_y=t, **common),
            Obstacle('wall_south', x=0.0, y=-hw - t / 2, size_x=self.length + 2 * t,
                     size_y=t, **common),
            Obstacle('wall_east', x=hl + t / 2, y=0.0, size_x=t, size_y=self.width,
                     **common),
            Obstacle('wall_west', x=-hl - t / 2, y=0.0, size_x=t, size_y=self.width,
                     **common),
        ]


@dataclass
class Placement:
    """World pose of one piece of the scene pool in a layout."""

    name: str
    x: float
    y: float
    yaw: float


@dataclass
class WorldDescription:
    """
    One random layout: everything needed to build and to evaluate a run.

    ``obstacles`` are the world-frame footprints of the placed pieces (what the
    referee measures clearance against); ``placements`` say where each piece of
    the scene pool stands, so the 3D world can be built or re-arranged.
    """

    seed: int
    arena: Arena
    start: Tuple[float, float]
    goal: Tuple[float, float]
    obstacles: List[Obstacle] = field(default_factory=list)
    placements: List[Placement] = field(default_factory=list)
    scene: str = 'blocks'
    start_yaw: float = 0.0

    def all_obstacles(self) -> List[Obstacle]:
        return self.arena.walls() + self.obstacles

    def to_dict(self) -> Dict:
        return {
            'scene': self.scene,
            'seed': self.seed,
            'arena': asdict(self.arena),
            'start': list(self.start),
            'start_yaw': round(self.start_yaw, 4),
            'goal': list(self.goal),
            'placements': [{'name': p.name, 'x': round(p.x, 4), 'y': round(p.y, 4),
                            'yaw': round(p.yaw, 4)} for p in self.placements],
            'obstacles': [o.to_dict() for o in self.obstacles],
        }

    @staticmethod
    def from_dict(d: Dict) -> 'WorldDescription':
        arena = dict(d['arena'])
        arena['wall_color'] = tuple(arena.get('wall_color', (0.22, 0.30, 0.48)))
        return WorldDescription(
            seed=int(d['seed']),
            arena=Arena(**arena),
            start=tuple(d['start']),
            goal=tuple(d['goal']),
            obstacles=[Obstacle.from_dict(o) for o in d['obstacles']],
            placements=[Placement(**p) for p in d.get('placements', [])],
            scene=d.get('scene', 'blocks'),
            start_yaw=float(d.get('start_yaw', 0.0)),
        )


def raycast_ranges(obstacles: Sequence[Obstacle], x: float, y: float, yaw: float,
                   angles, max_range: float, eps: float = 1e-3,
                   iterations: int = 96) -> np.ndarray:
    """
    Exact distances to the obstacle footprints along planar rays (sphere tracing).

    ``angles`` are relative to the heading ``yaw``; rays without a hit within
    ``max_range`` return ``inf``.  Used to measure the accuracy of the vision.
    """
    theta = np.asarray(angles, dtype=float) + yaw
    dx, dy = np.cos(theta), np.sin(theta)
    t = np.zeros(len(theta))
    active = np.ones(len(theta), dtype=bool)
    for _ in range(iterations):
        if not active.any():
            break
        idx = np.where(active)[0]
        d = min_signed_distance(obstacles, x + t[idx] * dx[idx], y + t[idx] * dy[idx])
        hit = d < eps
        t[idx[~hit]] += d[~hit]
        active[idx[hit]] = False
        active &= t <= max_range
    return np.where(t <= max_range, t, np.inf)
