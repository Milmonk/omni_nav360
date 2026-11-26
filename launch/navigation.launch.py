"""
360-degree visual navigation stack (perception, mapping, planning, control, evaluation).

Can be used on its own (e.g. with a real robot providing the camera topics and
TF) or is included by ``bringup.launch.py`` together with the simulation.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from omni_nav360.core.geometry import DEFAULT_GOAL


def generate_launch_description():
    share = get_package_share_directory('omni_nav360')
    params = LaunchConfiguration('params_file')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    common = [params, {'use_sim_time': use_sim_time}]

    supervisor = Node(
        package='omni_nav360', executable='mission_supervisor', name='mission_supervisor',
        output='screen',
        parameters=common + [{
            'world_description': LaunchConfiguration('world_description'),
            'runs': ParameterValue(LaunchConfiguration('runs'), value_type=int),
            'start_yaw': ParameterValue(LaunchConfiguration('start_yaw'), value_type=str),
            'results_dir': LaunchConfiguration('results_dir'),
            'shutdown_on_finish': ParameterValue(LaunchConfiguration('auto_exit'),
                                                 value_type=bool),
        }])

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config',
                                                                        'nav360.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('goal_x', default_value=str(DEFAULT_GOAL[0])),
        DeclareLaunchArgument('goal_y', default_value=str(DEFAULT_GOAL[1])),
        DeclareLaunchArgument('world_description', default_value='',
                              description='YAML of the generated world (evaluation only)'),
        DeclareLaunchArgument('results_dir',
                              default_value=os.path.expanduser('~/.ros/omni_nav360/results')),
        DeclareLaunchArgument('runs', default_value='1',
                              description='Runs per launch, each with a new random layout'),
        DeclareLaunchArgument('start_yaw', default_value='random',
                              description='Start heading of the later runs: random | radians'),
        DeclareLaunchArgument('auto_exit', default_value='false',
                              description='Shut everything down when the last run ends'),

        Node(package='omni_nav360', executable='panorama_stitcher', name='panorama_stitcher',
             output='screen', parameters=common),
        Node(package='omni_nav360', executable='obstacle_detector', name='obstacle_detector',
             output='screen', parameters=common),
        Node(package='omni_nav360', executable='occupancy_mapper', name='occupancy_mapper',
             output='screen', parameters=common),
        Node(package='omni_nav360', executable='global_planner', name='global_planner',
             output='screen',
             parameters=common + [{
                 'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
                 'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
             }]),
        Node(package='omni_nav360', executable='holonomic_controller',
             name='holonomic_controller', output='screen', parameters=common),
        supervisor,
        RegisterEventHandler(
            OnProcessExit(target_action=supervisor, on_exit=[EmitEvent(event=Shutdown(
                reason='mission finished'))]),
            condition=IfCondition(LaunchConfiguration('auto_exit'))),
    ])
