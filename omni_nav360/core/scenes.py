"""
Scenes: the pools of objects that the world generator arranges randomly.

A scene is a fixed *pool* of pieces plus the look of the floor and the walls.
For every run the generator picks a random subset of the pool and places it
at random poses; pieces that are not used wait below the floor, so one
running simulation can be re-arranged between runs without respawning models.

Two scenes are available:

``room``
    A furnished room (sofas, armchairs, cabinets, bookshelves, plants, lamps,
    ...) on a textured wooden floor.  Every piece is built from primitives.
``blocks``
    Abstract boxes and cylinders of random size and saturated colour on a
    plain grey floor.

Design rule for all pieces: the widest part of a piece stands on the floor
and nothing overhangs its footprint below the camera height.  The camera
measures the distance to the point where an obstacle meets the floor
(see ``floor_vision.py``), so an overhanging table top or a low shelf on thin
legs would be ranged incorrectly.  Parts above the camera height (lamp shade,
tree crown, top of a bar table) are harmless: they appear above the horizon.
"""

import colorsys
from dataclasses import dataclass, field
import math
from typing import Dict, List, Tuple

import numpy as np
from omni_nav360.core.geometry import Obstacle

RGB = Tuple[float, float, float]
PARKING_DEPTH = -5.0            # z of unused pieces (below the floor) [m]


@dataclass
class Part:
    """One primitive of a piece; coordinates in the piece frame (origin on the floor)."""

    shape: str                              # 'box' | 'cylinder' | 'sphere'
    size: Tuple[float, ...]                 # box (sx, sy, sz) | cylinder (r, h) | sphere (r,)
    xyz: Tuple[float, float, float]         # centre of the primitive
    color: RGB
    collide: bool = True


@dataclass
class Piece:
    """An object of the pool: its 3D parts and its footprint on the floor."""

    name: str
    kind: str
    parts: List[Part]
    footprint: List[Obstacle]               # in the piece frame

    def bounding_radius(self) -> float:
        return max(math.hypot(f.x, f.y) + f.bounding_radius() for f in self.footprint)

    def world_footprint(self, x: float, y: float, yaw: float) -> List[Obstacle]:
        """Footprint primitives of the piece placed at a world pose."""
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for k, f in enumerate(self.footprint):
            out.append(Obstacle(
                name=self.name if len(self.footprint) == 1 else f'{self.name}_{k}',
                shape=f.shape, x=x + c * f.x - s * f.y, y=y + s * f.x + c * f.y,
                yaw=yaw + f.yaw, radius=f.radius, size_x=f.size_x, size_y=f.size_y,
                height=f.height, color=f.color))
        return out


@dataclass
class Scene:
    name: str
    pieces: List[Piece]
    floor: str                              # 'parquet' | 'plain'
    floor_color: RGB
    wall_color: RGB
    default_count: int                      # pieces used per run by default
    by_name: Dict[str, Piece] = field(default_factory=dict)

    def __post_init__(self):
        self.by_name = {p.name: p for p in self.pieces}


# ------------------------------------------------------------------ helpers


def _top(part: Part) -> float:
    """Height of the highest point of a part."""
    half = {'box': part.size[-1] / 2, 'cylinder': part.size[-1] / 2, 'sphere': part.size[0]}
    return part.xyz[2] + half[part.shape]


def _box_piece(name, kind, sx, sy, parts, color) -> Piece:
    return Piece(name, kind, parts, [Obstacle(name, 'box', 0.0, 0.0, size_x=sx, size_y=sy,
                                              height=max(map(_top, parts)), color=color)])


def _round_piece(name, kind, radius, parts, color) -> Piece:
    return Piece(name, kind, parts, [Obstacle(name, 'cylinder', 0.0, 0.0, radius=radius,
                                              height=max(map(_top, parts)), color=color)])


def _shade(color: RGB, factor: float) -> RGB:
    return tuple(min(1.0, c * factor) for c in color)


def _seat(name: str, kind: str, width: float, depth: float, color: RGB) -> Piece:
    """Sofa / armchair: base, backrest, two armrests and seat cushions."""
    arm, back = 0.18, 0.22
    cushion = _shade(color, 1.25)
    parts = [
        Part('box', (width, depth, 0.40), (0.0, 0.0, 0.20), color),
        Part('box', (width, back, 0.85), (0.0, depth / 2 - back / 2, 0.425), color),
        Part('box', (arm, depth, 0.60), (-width / 2 + arm / 2, 0.0, 0.30), color),
        Part('box', (arm, depth, 0.60), (width / 2 - arm / 2, 0.0, 0.30), color),
    ]
    seats = 2 if width > 1.3 else 1
    seat_w = (width - 2 * arm) / seats
    for i in range(seats):
        cx = -width / 2 + arm + seat_w * (i + 0.5)
        parts.append(Part('box', (seat_w - 0.04, depth - back - 0.06, 0.10),
                          (cx, -back / 2, 0.45), cushion, collide=False))
    return _box_piece(name, kind, width, depth, parts, color)


def _cabinet(name: str, width: float, depth: float, height: float, color: RGB,
             top: RGB) -> Piece:
    parts = [Part('box', (width, depth, height), (0.0, 0.0, height / 2), color),
             Part('box', (width, depth, 0.03), (0.0, 0.0, height + 0.015), top, collide=False)]
    return _box_piece(name, 'cabinet', width, depth, parts, color)


def _bookshelf(name: str, color: RGB, books: List[RGB]) -> Piece:
    width, depth, height = 0.90, 0.36, 1.80
    parts = [Part('box', (width, depth - 0.02, height), (0.0, 0.01, height / 2), color)]
    for i, book in enumerate(books):                    # coloured rows of books in the front
        parts.append(Part('box', (width - 0.10, 0.02, 0.24),
                          (0.0, -depth / 2 + 0.01, 0.35 + 0.36 * i), book, collide=False))
    return _box_piece(name, 'bookshelf', width, depth, parts, color)


def _plant(name: str, pot: RGB) -> Piece:
    leaf = (0.16, 0.45, 0.20)
    parts = [
        Part('cylinder', (0.20, 0.38), (0.0, 0.0, 0.19), pot),
        Part('cylinder', (0.03, 0.62), (0.0, 0.0, 0.69), (0.35, 0.24, 0.14), collide=False),
        Part('sphere', (0.32,), (0.0, 0.0, 1.30), leaf, collide=False),
        Part('sphere', (0.22,), (0.14, 0.10, 1.58), _shade(leaf, 1.2), collide=False),
    ]
    return _round_piece(name, 'plant', 0.20, parts, pot)


def _lamp(name: str, base: RGB) -> Piece:
    parts = [
        Part('cylinder', (0.17, 0.10), (0.0, 0.0, 0.05), base),
        Part('cylinder', (0.015, 1.40), (0.0, 0.0, 0.80), (0.75, 0.75, 0.78), collide=False),
        Part('cylinder', (0.20, 0.30), (0.0, 0.0, 1.60), (0.97, 0.95, 0.88), collide=False),
    ]
    return _round_piece(name, 'lamp', 0.17, parts, base)


def _bistro_table(name: str, color: RGB) -> Piece:
    """High table on a central column: the robot's mast passes below its top."""
    parts = [
        Part('cylinder', (0.25, 0.06), (0.0, 0.0, 0.03), color),
        Part('cylinder', (0.04, 0.99), (0.0, 0.0, 0.555), color, collide=False),
        Part('cylinder', (0.38, 0.04), (0.0, 0.0, 1.07), (0.93, 0.93, 0.91), collide=False),
    ]
    return _round_piece(name, 'bistro_table', 0.25, parts, color)


# ------------------------------------------------------------------- scenes
# Furniture colours avoid yellow-brown hues: they would resemble the wooden
# floor, and the floor is recognised by its colour.

WHITE = (0.93, 0.93, 0.91)
ANTHRACITE = (0.20, 0.21, 0.24)


def _room_scene() -> Scene:
    pieces = [
        _seat('sofa_1', 'sofa', 2.00, 0.90, (0.36, 0.42, 0.52)),
        _seat('sofa_2', 'sofa', 1.60, 0.85, (0.22, 0.38, 0.30)),
        _seat('armchair_1', 'armchair', 0.90, 0.85, (0.50, 0.16, 0.20)),
        _seat('armchair_2', 'armchair', 0.90, 0.85, (0.12, 0.42, 0.45)),
        _seat('armchair_3', 'armchair', 0.85, 0.80, (0.42, 0.33, 0.58)),
        _cabinet('cabinet_1', 1.20, 0.45, 0.85, WHITE, ANTHRACITE),
        _cabinet('cabinet_2', 1.00, 0.45, 1.10, ANTHRACITE, WHITE),
        _cabinet('coffee_table_1', 1.00, 0.60, 0.42, WHITE, ANTHRACITE),
        _cabinet('coffee_table_2', 0.80, 0.50, 0.42, (0.13, 0.18, 0.30), WHITE),
        _bookshelf('bookshelf_1', WHITE, [(0.70, 0.15, 0.15), (0.15, 0.35, 0.65),
                                          (0.15, 0.50, 0.30), (0.45, 0.25, 0.55)]),
        _bookshelf('bookshelf_2', (0.13, 0.18, 0.30), [(0.85, 0.85, 0.80), (0.75, 0.20, 0.25),
                                                       (0.20, 0.55, 0.60), (0.90, 0.90, 0.85)]),
        _round_piece('pouf_1', 'pouf', 0.28,
                     [Part('cylinder', (0.28, 0.40), (0.0, 0.0, 0.20), (0.88, 0.40, 0.34))],
                     (0.88, 0.40, 0.34)),
        _round_piece('pouf_2', 'pouf', 0.25,
                     [Part('cylinder', (0.25, 0.36), (0.0, 0.0, 0.18), (0.30, 0.50, 0.75))],
                     (0.30, 0.50, 0.75)),
        _plant('plant_1', WHITE),
        _plant('plant_2', ANTHRACITE),
        _plant('plant_3', (0.20, 0.35, 0.62)),
        _lamp('lamp_1', ANTHRACITE),
        _lamp('lamp_2', WHITE),
        _box_piece('box_1', 'storage_box', 0.50, 0.40,
                   [Part('box', (0.50, 0.40, 0.40), (0.0, 0.0, 0.20), (0.72, 0.18, 0.20))],
                   (0.72, 0.18, 0.20)),
        _box_piece('box_2', 'storage_box', 0.45, 0.45,
                   [Part('box', (0.45, 0.45, 0.45), (0.0, 0.0, 0.225), (0.18, 0.40, 0.72))],
                   (0.18, 0.40, 0.72)),
        _bistro_table('bistro_table_1', ANTHRACITE),
    ]
    return Scene('room', pieces, floor='parquet', floor_color=(0.70, 0.55, 0.38),
                 wall_color=(0.92, 0.92, 0.90), default_count=14)


def _blocks_scene(count: int = 30, pool_seed: int = 2026) -> Scene:
    rng = np.random.default_rng(pool_seed)
    pieces = []
    for i in range(count):
        color = colorsys.hsv_to_rgb(rng.uniform(0, 1), rng.uniform(0.55, 0.95),
                                    rng.uniform(0.45, 0.95))
        height = float(rng.uniform(0.45, 1.3))
        name = f'block_{i:02d}'
        if rng.random() < 0.55:
            r = float(rng.uniform(0.15, 0.42))
            pieces.append(_round_piece(
                name, 'cylinder', r, [Part('cylinder', (r, height), (0, 0, height / 2), color)],
                color))
        else:
            sx, sy = (float(v) for v in rng.uniform(0.3, 0.95, 2))
            pieces.append(_box_piece(
                name, 'box', sx, sy, [Part('box', (sx, sy, height), (0, 0, height / 2), color)],
                color))
    return Scene('blocks', pieces, floor='plain', floor_color=(0.62, 0.62, 0.62),
                 wall_color=(0.22, 0.30, 0.48), default_count=22)


_SCENES = {'room': _room_scene, 'blocks': _blocks_scene}
SCENE_NAMES = tuple(_SCENES)


def get_scene(name: str) -> Scene:
    """Return a scene by name (the pool is deterministic, so this is repeatable)."""
    if name not in _SCENES:
        raise ValueError(f'Unknown scene "{name}", choose one of {SCENE_NAMES}')
    return _SCENES[name]()
