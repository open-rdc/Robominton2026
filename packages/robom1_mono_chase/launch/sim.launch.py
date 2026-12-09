"""Single-camera approach fixture; no LiDAR, perception truth or racket actions."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    share = Path(get_package_share_directory('robom1_mono_chase'))
    description = Path(get_package_share_directory('robom1_description'))
    robot = xacro.process_file(str(description/'urdf'/'robom1.urdf.xacro')).toxml()
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('debug', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('encoding', default_value='bgr8', choices=['bgr8', 'rgb8', 'mono8']),
        DeclareLaunchArgument('motion', default_value='fixed', choices=['fixed', 'oscillate']),
        DeclareLaunchArgument('enable_motion', default_value='true', choices=['true', 'false']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}], output='screen'),
        Node(package='robom1_control', executable='base_sim',
             parameters=[{'initial_x': 1., 'initial_y': 0., 'max_speed': .6,
                          'acceleration': .6, 'command_timeout': .25}], output='screen'),
        Node(package='robom1_mono_chase', executable='camera_fixture',
             parameters=[{'motion': LaunchConfiguration('motion'), 'encoding': LaunchConfiguration('encoding'), 'ball_diameter': .05}], output='screen'),
        Node(package='robom1_mono_chase', executable='mono_chase',
             parameters=[str(share/'config'/'chase.yaml'),
                         {'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
                          'publish_debug': ParameterValue(LaunchConfiguration('debug'), value_type=bool)}],
             output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(share/'rviz'/'chase.rviz')], output='screen'),
    ])
