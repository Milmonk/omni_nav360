"""
Random world generator for Gazebo Harmonic.

Given a seed, the generator picks a random subset of the scene's pool of
pieces (furniture of the ``room`` scene or abstract ``blocks``) and places it
at random poses inside a walled arena.  A share of the pieces is deliberately
placed near the straight start-goal line so that the direct route is blocked
and the robot really has to navigate.  Every candidate layout is verified on
a ground-truth grid: it is accepted only if a collision-free route for the
robot footprint exists.  The same seed always yields the same layout.

Outputs an SDF world (all pool pieces; unused ones are parked below the
floor, so a running simulation can be re-arranged for the next run) and a
YAML description used by the evaluation.

Usage::

    ros2 run omni_nav360 generate_world --seed 7 --scene room --out /tmp/w
"""

import argparse
import math
import os
from typing import List, Optional, Tuple

import cv2
import numpy as np
from omni_nav360.core.geometry import (Arena, DEFAULT_ARENA_SIZE, DEFAULT_GOAL, DEFAULT_START,
                                       min_signed_distance, Obstacle, Placement,
                                       world_file_base, WorldDescription)
from omni_nav360.core.planning import build_costmap, GridSpec, path_length, plan
from omni_nav360.core.scenes import get_scene, PARKING_DEPTH, Part, Piece, Scene, SCENE_NAMES
import yaml

# Gazebo visibility flags: the navigation cameras use visibility_mask = 0x1,
# helper visuals (start/goal markers) use flag 0x2, so only the GUI sees them.
MARKER_VISIBILITY_FLAG = 0x2


def _perimeter_points(obs: Obstacle, n: int = 48) -> np.ndarray:
    if obs.shape == 'cylinder':
        t = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
        return np.stack([obs.x + obs.radius * np.cos(t), obs.y + obs.radius * np.sin(t)], 1)
    hx, hy = obs.size_x / 2, obs.size_y / 2
    k = n // 4
    s = np.linspace(-1.0, 1.0, k, endpoint=False)
    local = np.concatenate([
        np.stack([s * hx, np.full(k, -hy)], 1), np.stack([np.full(k, hx), s * hy], 1),
        np.stack([-s * hx, np.full(k, hy)], 1), np.stack([np.full(k, -hx), -s * hy], 1)])
    c, si = math.cos(obs.yaw), math.sin(obs.yaw)
    rot = np.array([[c, -si], [si, c]])
    return local @ rot.T + np.array([obs.x, obs.y])


def ground_truth_grid(world: WorldDescription, resolution: float = 0.05
                      ) -> Tuple[np.ndarray, GridSpec]:
    """Rasterise the true obstacle footprints of a world."""
    a = world.arena
    margin = a.wall_thickness + 0.3
    spec = GridSpec(-a.length / 2 - margin, -a.width / 2 - margin, resolution,
                    int(math.ceil((a.length + 2 * margin) / resolution)),
                    int(math.ceil((a.width + 2 * margin) / resolution)))
    xs = spec.origin_x + (np.arange(spec.width) + 0.5) * resolution
    ys = spec.origin_y + (np.arange(spec.height) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)
    occupied = min_signed_distance(world.all_obstacles(), gx, gy) <= 0.0
    return occupied, spec


def reference_path(world: WorldDescription, robot_radius: float, resolution: float = 0.05
                   ) -> Optional[List[Tuple[float, float]]]:
    """Shortest collision-free path on the true map (an upper bound on optimal)."""
    occupied, spec = ground_truth_grid(world, resolution)
    cost, _ = build_costmap(occupied, resolution, robot_radius, 0.0, cost_scale=0.0)
    return plan(cost, spec, world.start, world.goal, escape_radius=0.0)


def generate_world(seed: int, num_obstacles: Optional[int] = None,
                   arena: Optional[Arena] = None,
                   start: Tuple[float, float] = DEFAULT_START,
                   goal: Tuple[float, float] = DEFAULT_GOAL,
                   scene: str = 'room', start_yaw: Optional[float] = None,
                   robot_radius: float = 0.22, min_gap: float = 0.7,
                   start_goal_clearance: float = 1.1, corridor_bias: float = 0.45,
                   min_blocking: int = 2, passage_margin: float = 0.15,
                   max_attempts: int = 300) -> WorldDescription:
    """
    Sample a random, provably traversable layout of the scene.

    ``num_obstacles`` pieces are drawn from the scene pool (default: the
    scene's own count).  ``start_yaw=None`` draws a random start heading.
    A layout is accepted only if a route exists on which the robot body keeps
    at least ``passage_margin`` to every obstacle, i.e. a failed run is always
    the fault of the navigation and never of an unsolvable layout.
    """
    scn = get_scene(scene)
    arena = arena or Arena()
    arena.wall_color = scn.wall_color
    count = min(num_obstacles or scn.default_count, len(scn.pieces))
    rng = np.random.default_rng(seed)
    hl, hw = arena.length / 2, arena.width / 2
    walls = arena.walls()
    sx, sy = start
    gx, gy = goal
    line_len = math.hypot(gx - sx, gy - sy)
    ux, uy = (gx - sx) / line_len, (gy - sy) / line_len
    line_t = np.linspace(0.0, 1.0, 400)
    line_x, line_y = sx + line_t * (gx - sx), sy + line_t * (gy - sy)

    for _attempt in range(max_attempts):
        chosen = [scn.pieces[i] for i in rng.choice(len(scn.pieces), count, replace=False)]
        placements: List[Placement] = []
        obstacles: List[Obstacle] = []
        blocking = 0
        for piece in chosen:
            for _try in range(300):
                if rng.random() < corridor_bias:
                    # Near the straight start->goal line: blocks the naive route.
                    t = rng.uniform(0.15, 0.85) * line_len
                    off = rng.normal(0.0, 0.45)
                    x, y = sx + ux * t - uy * off, sy + uy * t + ux * off
                else:
                    x, y = rng.uniform(-hl, hl), rng.uniform(-hw, hw)
                yaw = rng.uniform(-math.pi, math.pi)
                prims = piece.world_footprint(float(x), float(y), float(yaw))
                rim = np.concatenate([_perimeter_points(f) for f in prims])
                # Keep the start and goal areas free.
                if min(np.min(np.hypot(rim[:, 0] - px, rim[:, 1] - py))
                       for px, py in (start, goal)) < start_goal_clearance:
                    continue
                if min(math.hypot(x - px, y - py) for px, py in (start, goal)) \
                        < start_goal_clearance + piece.bounding_radius():
                    continue
                # Free gap to the walls and to every other piece.
                if np.min(min_signed_distance(walls + obstacles, rim[:, 0], rim[:, 1])) \
                        < min_gap:
                    continue
                placements.append(Placement(piece.name, float(x), float(y), float(yaw)))
                obstacles += prims
                blocking += bool(np.any(min_signed_distance(prims, line_x, line_y)
                                        < robot_radius))
                break
            else:
                break                                   # piece does not fit: new attempt
        if len(placements) < count or blocking < min_blocking:
            continue
        world = WorldDescription(seed, arena, tuple(start), tuple(goal), obstacles,
                                 placements, scene)
        if reference_path(world, robot_radius + passage_margin, resolution=0.1) is not None:
            world.start_yaw = float(rng.uniform(-math.pi, math.pi)) if start_yaw is None \
                else float(start_yaw)
            return world
    raise RuntimeError(f'Could not generate a traversable world for seed {seed}')


def model_poses(world: WorldDescription) -> List[Tuple[str, float, float, float, float]]:
    """Pose ``(name, x, y, z, yaw)`` of *every* pool piece: placed or parked below the floor."""
    placed = {p.name: p for p in world.placements}
    poses = []
    for i, piece in enumerate(get_scene(world.scene).pieces):
        if piece.name in placed:
            p = placed[piece.name]
            poses.append((piece.name, p.x, p.y, 0.0, p.yaw))
        else:
            poses.append((piece.name, -30.0 + 2.5 * i, 30.0, PARKING_DEPTH, 0.0))
    return poses


# --------------------------------------------------------------- floor texture


def parquet_texture(length: float, width: float, color, px_per_m: int = 160,
                    seed: int = 11) -> np.ndarray:
    """
    Procedural wooden floor (BGR image): staggered planks, tone variation, grain, seams.

    The texture is deterministic; brightness varies by a few percent between
    planks, which the adaptive floor model of the vision tolerates.
    """
    rng = np.random.default_rng(seed)
    h, w = int(round(width * px_per_m)), int(round(length * px_per_m))
    plank_w, plank_l = int(0.14 * px_per_m), int(1.2 * px_per_m)
    tone = np.ones((h, w), np.float32)
    xs = np.arange(w)
    for row, y0 in enumerate(range(0, h, plank_w)):
        offset = int(rng.integers(0, plank_l))
        idx = (xs + offset) // plank_l
        factors = rng.uniform(0.94, 1.06, int(idx.max()) + 1).astype(np.float32)
        tone[y0:y0 + plank_w] = factors[idx][None, :]
        tone[y0:y0 + plank_w, (xs + offset) % plank_l == 0] *= 0.86      # plank ends
        tone[y0, :] *= 0.86                                               # long seams
    grain = rng.normal(0.0, 1.0, (h, max(2, w // 24))).astype(np.float32)
    grain = cv2.GaussianBlur(cv2.resize(grain, (w, h), interpolation=cv2.INTER_LINEAR),
                             (0, 0), sigmaX=6.0, sigmaY=0.8)
    tone *= 1.0 + 0.015 * grain
    bgr = np.array(color[::-1], np.float32)[None, None, :] * tone[:, :, None]
    return np.clip(bgr * 255.0, 0, 255).astype(np.uint8)


# --------------------------------------------------------------------------- SDF


def _material(rgb, specular=0.1) -> str:
    r, g, b = rgb
    return (f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>'
            f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
            f'<specular>{specular} {specular} {specular} 1</specular></material>')


def _part_geometry(part: Part) -> str:
    if part.shape == 'cylinder':
        return (f'<cylinder><radius>{part.size[0]:.4f}</radius>'
                f'<length>{part.size[1]:.4f}</length></cylinder>')
    if part.shape == 'sphere':
        return f'<sphere><radius>{part.size[0]:.4f}</radius></sphere>'
    return f'<box><size>{part.size[0]:.4f} {part.size[1]:.4f} {part.size[2]:.4f}</size></box>'


def _piece_model(piece: Piece, x: float, y: float, z: float, yaw: float) -> str:
    items = []
    for i, part in enumerate(piece.parts):
        geom = _part_geometry(part)
        pose = f'<pose>{part.xyz[0]:.4f} {part.xyz[1]:.4f} {part.xyz[2]:.4f} 0 0 0</pose>'
        if part.collide:
            items.append(f'<collision name="c{i}">{pose}<geometry>{geom}</geometry></collision>')
        items.append(f'<visual name="v{i}">{pose}<geometry>{geom}</geometry>'
                     f'{_material(part.color)}</visual>')
    body = '\n        '.join(items)
    return f"""
    <model name="{piece.name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        {body}
      </link>
    </model>"""


def _wall_model(obs: Obstacle) -> str:
    geom = f'<box><size>{obs.size_x:.4f} {obs.size_y:.4f} {obs.height:.4f}</size></box>'
    return f"""
    <model name="{obs.name}">
      <static>true</static>
      <pose>{obs.x:.4f} {obs.y:.4f} {obs.height / 2:.4f} 0 0 {obs.yaw:.4f}</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual"><geometry>{geom}</geometry>{_material(obs.color)}</visual>
      </link>
    </model>"""


def _floor_model(scene: Scene, arena: Arena, texture: Optional[str]) -> str:
    """Collision plane + visible floor (textured inside the arena for the parquet scene)."""
    outer = f'{arena.length + 30} {arena.width + 30}'
    inner = f'{arena.length + 2 * arena.wall_thickness} {arena.width + 2 * arena.wall_thickness}'
    if texture:
        visuals = f"""<visual name="surroundings">
          <pose>0 0 -0.01 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{outer}</size></plane></geometry>
          {_material((0.55, 0.55, 0.55), 0.0)}
        </visual>
        <visual name="floor">
          <geometry><plane><normal>0 0 1</normal><size>{inner}</size></plane></geometry>
          <material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
            <pbr><metal>
              <albedo_map>{texture}</albedo_map>
              <roughness>1.0</roughness><metalness>0.0</metalness>
            </metal></pbr>
          </material>
        </visual>"""
    else:
        visuals = f"""<visual name="floor">
          <geometry><plane><normal>0 0 1</normal><size>{outer}</size></plane></geometry>
          {_material(scene.floor_color, 0.0)}
        </visual>"""
    return f"""
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{outer}</size></plane></geometry>
          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
        </collision>
        {visuals}
      </link>
    </model>"""


def _marker(name: str, x: float, y: float, rgb, label_height: float = 1.6) -> str:
    """GUI-only start/goal marker (invisible to the robot cameras)."""
    flags = MARKER_VISIBILITY_FLAG
    mat = _material(rgb, 0.0)
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} 0 0 0 0</pose>
      <link name="link">
        <visual name="pad">
          <pose>0 0 0.003 0 0 0</pose>
          <geometry><cylinder><radius>0.35</radius><length>0.004</length></cylinder></geometry>
          {mat}<visibility_flags>{flags}</visibility_flags>
        </visual>
        <visual name="pole">
          <pose>0 0 {label_height / 2:.3f} 0 0 0</pose>
          <geometry>
            <cylinder><radius>0.015</radius><length>{label_height:.3f}</length></cylinder>
          </geometry>
          {mat}<visibility_flags>{flags}</visibility_flags>
        </visual>
        <visual name="flag">
          <pose>0.14 0 {label_height - 0.1:.3f} 0 0 0</pose>
          <geometry><box><size>0.26 0.01 0.18</size></box></geometry>
          {mat}<visibility_flags>{flags}</visibility_flags>
        </visual>
      </link>
    </model>"""


_GUI = """
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.5 0.5 0.5</ambient_light>
        <background_color>0.72 0.80 0.90</background_color>
        <camera_pose>{cam_x} {cam_y} {cam_z} 0 0.82 1.5708</camera_pose>
      </plugin>
      <plugin filename="EntityContextMenuPlugin" name="Entity context menu">
        <gz-gui><property key="state" type="string">floating</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui><property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control">
        <gz-gui><property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="CameraTracking" name="Camera Tracking">
        <gz-gui><property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <gz-gui><title>World control</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">72</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View">
            <line own="left" target="left"/><line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>
        <use_event>true</use_event>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <gz-gui><title>World stats</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">110</property>
          <property type="double" key="width">290</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View">
            <line own="right" target="right"/><line own="bottom" target="bottom"/>
          </anchors>
        </gz-gui>
        <sim_time>true</sim_time><real_time>true</real_time>
        <real_time_factor>true</real_time_factor><iterations>true</iterations>
      </plugin>
    </gui>"""


def world_to_sdf(world: WorldDescription, floor_texture: Optional[str] = None,
                 world_name: str = 'nav360_world') -> str:
    a = world.arena
    scene = get_scene(world.scene)
    walls = ''.join(_wall_model(o) for o in a.walls())
    pieces = ''.join(_piece_model(scene.by_name[name], x, y, z, yaw)
                     for name, x, y, z, yaw in model_poses(world))
    markers = _marker('start_marker', *world.start, (0.1, 0.75, 0.2)) + \
        _marker('goal_marker', *world.goal, (0.95, 0.15, 0.1))
    gui = _GUI.format(cam_x=0.0, cam_y=-(a.width / 2 + 5.0), cam_z=a.length * 0.58)
    return f"""<?xml version="1.0" ?>
<!-- Auto-generated by omni_nav360/world_gen.py  (scene = {world.scene}, seed = {world.seed}) -->
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
{gui}
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.72 0.80 0.90 1</background>
      <shadows>false</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.05 0.05 0.05 1</specular>
      <direction>-0.35 0.25 -0.9</direction>
    </light>
{_floor_model(scene, a, floor_texture)}
{walls}
{pieces}
{markers}
  </world>
</sdf>
"""


def write_world(world: WorldDescription, out_dir: str, robot_radius: float = 0.22
                ) -> Tuple[str, str]:
    """Write ``<out_dir>/world_<scene>_seed<N>.sdf`` and the matching YAML description."""
    os.makedirs(out_dir, exist_ok=True)
    scene = get_scene(world.scene)
    a = world.arena
    texture = None
    if scene.floor == 'parquet':
        length, width = a.length + 2 * a.wall_thickness, a.width + 2 * a.wall_thickness
        texture = os.path.join(out_dir, f'parquet_{length:.1f}x{width:.1f}.png')
        if not os.path.isfile(texture):
            cv2.imwrite(texture, parquet_texture(length, width, scene.floor_color))
    base = world_file_base(out_dir, world.scene, world.seed)
    with open(base + '.sdf', 'w') as f:
        f.write(world_to_sdf(world, texture))
    desc = world.to_dict()
    desc['num_obstacles'] = len(world.placements)
    ref = reference_path(world, robot_radius)
    desc['reference_path_length'] = round(path_length(ref), 3) if ref else None
    desc['straight_line_length'] = round(math.dist(world.start, world.goal), 3)
    with open(base + '.yaml', 'w') as f:
        yaml.safe_dump(desc, f, sort_keys=False)
    return base + '.sdf', base + '.yaml'


def main(argv=None):
    p = argparse.ArgumentParser(description='Generate a random traversable world.')
    p.add_argument('--seed', type=int, default=7)
    p.add_argument('--scene', choices=SCENE_NAMES, default='room')
    p.add_argument('--obstacles', type=int, default=None, help='pieces used (scene default)')
    p.add_argument('--start', type=float, nargs=2, default=DEFAULT_START)
    p.add_argument('--goal', type=float, nargs=2, default=DEFAULT_GOAL)
    p.add_argument('--arena', type=float, nargs=2, default=DEFAULT_ARENA_SIZE,
                   help='length width [m]')
    p.add_argument('--start-yaw', type=float, default=None,
                   help='start heading [rad] (default: random)')
    p.add_argument('--out', default=os.path.expanduser('~/.ros/omni_nav360/worlds'))
    args = p.parse_args(argv)
    world = generate_world(args.seed, args.obstacles, Arena(*args.arena),
                           tuple(args.start), tuple(args.goal), scene=args.scene,
                           start_yaw=args.start_yaw)
    sdf, desc = write_world(world, args.out)
    print(f'World written to {sdf}\nDescription   {desc}')


if __name__ == '__main__':
    main()
