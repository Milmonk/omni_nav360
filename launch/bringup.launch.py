"""
Complete demo: random world + Gazebo Harmonic + robot + 360-degree navigation + RViz.

Examples::

    ros2 launch omni_nav360 bringup.launch.py                      # furnished room, 3 runs
    ros2 launch omni_nav360 bringup.launch.py seed:=42 runs:=10
    ros2 launch omni_nav360 bringup.launch.py scene:=blocks obstacles:=50
    ros2 launch omni_nav360 bringup.launch.py start_yaw:=3.14159   # robot faces away from goal
    ros2 launch omni_nav360 bringup.launch.py headless:=true rviz:=false auto_exit:=true
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from omni_nav360.core.geometry import Arena, DEFAULT_ARENA_SIZE, DEFAULT_GOAL, DEFAULT_START
from omni_nav360.core.world_gen import generate_world, ROBOT_SPAWN_Z, write_world
import xacro


def kill_orphaned_gazebo(world_sdf: str):
    subprocess.run(['pkill', '-f', f'gz sim .*{world_sdf}'], check=False)


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory('omni_nav360')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    seed = int(arg('seed'))
    start = (float(arg('start_x')), float(arg('start_y')))
    goal = (float(arg('goal_x')), float(arg('goal_y')))
    headless = arg('headless').lower() == 'true'
    start_yaw = None if arg('start_yaw') == 'random' else float(arg('start_yaw'))
    obstacles = int(arg('obstacles')) if arg('obstacles') else None

    # 1) random, provably traversable layout of the chosen scene (first run)
    world = generate_world(seed, obstacles,
                           Arena(float(arg('arena_length')), float(arg('arena_width'))),
                           start, goal, scene=arg('scene'), start_yaw=start_yaw)
    world_sdf, world_yaml = write_world(world, os.path.expanduser(arg('world_dir')))

    # 2) robot description
    robot_description = xacro.process_file(
        os.path.join(share, 'urdf', 'omni_robot.urdf.xacro')).toxml()

    gz_flags = '-r -s --headless-rendering' if headless else '-r'
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'{gz_flags} -v 1 {world_sdf}',
                          'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='log')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='log',
        arguments=['-topic', 'robot_description', '-name', 'omni_bot',
                   '-x', str(start[0]), '-y', str(start[1]), '-z', str(ROBOT_SPAWN_Z),
                   '-Y', str(world.start_yaw)])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='log',
        parameters=[{'config_file': os.path.join(share, 'config', 'gz_bridge.yaml'),
                     'use_sim_time': True}])

    # Gazebo's odometry is expressed in the world frame, hence map == odom.
    map_to_odom = Node(
        package='tf2_ros', executable='static_transform_publisher', output='log',
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
        launch_arguments={'goal_x': str(goal[0]), 'goal_y': str(goal[1]),
                          'world_description': world_yaml,
                          'runs': arg('runs'),
                          'start_yaw': arg('start_yaw'),
                          'results_dir': arg('results_dir'),
                          'auto_exit': arg('auto_exit'),
                          'use_sim_time': 'true'}.items())

    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', os.path.join(share, 'config', 'nav360.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    # The `gz` ruby wrapper does not always forward termination signals to the
    # simulation server it forked; make sure no orphaned server survives us.
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
        function=lambda _ctx: kill_orphaned_gazebo(world_sdf))]))

    info = LogInfo(msg=(
        f'[omni_nav360] scene "{world.scene}", seed {seed}: {len(world.placements)} randomly '
        f'placed pieces, start {start} (heading {world.start_yaw:.2f} rad), goal {goal}, '
        f'{arg("runs")} run(s)\n  world: {world_sdf}'))

    return [info, cleanup, gazebo, robot_state_publisher, spawn, bridge, map_to_odom,
            navigation, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='7',
                              description='Random seed of the first layout (run k: seed+k-1)'),
        DeclareLaunchArgument('scene', default_value='room',
                              description='room (furniture, wooden floor) | blocks'),
        DeclareLaunchArgument('runs', default_value='3',
                              description='Runs per launch, each with a new random layout'),
        DeclareLaunchArgument('obstacles', default_value='',
                              description='Pieces per layout (empty = scene default)'),
        DeclareLaunchArgument('arena_length', default_value=str(DEFAULT_ARENA_SIZE[0])),
        DeclareLaunchArgument('arena_width', default_value=str(DEFAULT_ARENA_SIZE[1])),
        DeclareLaunchArgument('start_x', default_value=str(DEFAULT_START[0])),
        DeclareLaunchArgument('start_y', default_value=str(DEFAULT_START[1])),
        DeclareLaunchArgument('start_yaw', default_value='random',
                              description='Start heading: random | radians'),
        DeclareLaunchArgument('goal_x', default_value=str(DEFAULT_GOAL[0])),
        DeclareLaunchArgument('goal_y', default_value=str(DEFAULT_GOAL[1])),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without GUI (server + offscreen rendering)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('auto_exit', default_value='false'),
        DeclareLaunchArgument('world_dir',
                              default_value=os.path.expanduser('~/.ros/omni_nav360/worlds')),
        DeclareLaunchArgument('results_dir',
                              default_value=os.path.expanduser('~/.ros/omni_nav360/results')),
        OpaqueFunction(function=launch_setup),
    ])
