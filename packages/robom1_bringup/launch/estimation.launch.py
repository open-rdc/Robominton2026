"""Stationary-base perception experiment. Does not use truth for aiming/following."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('robom1_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('evaluate', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('aim_lidar', default_value='true', choices=['true', 'false']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'sim.launch.py')),
            launch_arguments={'rviz': LaunchConfiguration('rviz'), 'demo': 'false',
                              'follow_goal': 'false', 'impact_demo': 'false'}.items()),
        Node(package='robom1_perception', executable='shuttle_estimator',
             name='shuttle_estimator', output='screen',
             parameters=[str(share / 'config' / 'estimation.yaml'),
                         {'aim_lidar': ParameterValue(LaunchConfiguration('aim_lidar'), value_type=bool),
                          'use_lidar': ParameterValue(LaunchConfiguration('use_lidar'), value_type=bool)}]),
        Node(package='robom1_perception', executable='shuttle_evaluator',
             name='shuttle_evaluator', output='screen',
             condition=IfCondition(LaunchConfiguration('evaluate'))),
    ])
