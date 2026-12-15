"""Single-camera approach/throw fixture. Camera pose matches URDF and rendering."""
from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def launch_nodes(context):
    share = Path(get_package_share_directory('robom1_mono_chase'))
    description = Path(get_package_share_directory('robom1_description'))
    pitch = float(LaunchConfiguration('camera_pitch').perform(context))
    focal = float(LaunchConfiguration('camera_focal').perform(context))
    if not math.isfinite(pitch) or not -.5 < pitch < 1.5 or not math.isfinite(focal) or focal <= 0:
        raise ValueError('Invalid camera pitch or focal length')
    geometry = {key: float(LaunchConfiguration(key).perform(context))
                for key in ['wheelbase', 'track', 'wheel_radius', 'max_wheel_speed']}
    if not all(math.isfinite(v) and v > 0 for v in geometry.values()):
        raise ValueError('Wheel geometry and speed limit must be positive and finite')
    rviz_config = LaunchConfiguration('rviz_config').perform(context) or str(share/'rviz'/'chase.rviz')
    robot = xacro.process_file(str(description/'urdf'/'robom1.urdf.xacro'),
                              mappings={'camera_pitch': str(pitch), 'drive_model': 'omni',
                                        'show_racket': LaunchConfiguration('show_racket').perform(context),
                                        **{k: str(v) for k, v in geometry.items() if k != 'max_wheel_speed'}}).toxml()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}], output='screen'),
        Node(package='robom1_control', executable='base_sim',
             parameters=[{'initial_x': 1., 'initial_y': 0., 'max_speed': .6,
                          'acceleration': .6, 'command_timeout': .25,
                          'drive_model': 'omni', **geometry}], output='screen'),
        Node(package='robom1_mono_chase', executable='camera_fixture',
             parameters=[{'motion': LaunchConfiguration('motion'), 'encoding': LaunchConfiguration('encoding'),
                          'ball_diameter': .05, 'camera_pitch': pitch, 'camera_focal': focal,
                          'show_racket': ParameterValue(LaunchConfiguration('show_racket'), value_type=bool),
                          'throw_time_scale': ParameterValue(LaunchConfiguration('throw_time_scale'), value_type=float)}], output='screen'),
        Node(package='robom1_mono_chase', executable='mono_chase',
             parameters=[str(share/'config'/'chase.yaml'),
                         {'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
                          'publish_debug': ParameterValue(LaunchConfiguration('debug'), value_type=bool)}], output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', rviz_config], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('show_racket', default_value='true', choices=['true','false']),
        DeclareLaunchArgument('rviz_config', default_value='', description='Optional RViz config path.'),
        DeclareLaunchArgument('debug', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('encoding', default_value='bgr8', choices=['bgr8', 'rgb8', 'mono8']),
        DeclareLaunchArgument('motion', default_value='fixed', choices=['fixed', 'oscillate', 'throw']),
        DeclareLaunchArgument('enable_motion', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_pitch', default_value='0.0', description='Fixed camera downward pitch, rad.'),
        DeclareLaunchArgument('camera_focal', default_value='500.0', description='Pinhole fx=fy, pixels.'),
        DeclareLaunchArgument('throw_time_scale', default_value='1.0', description='Ball-only slow motion (0,1]; robot and camera keep real time.'),
        DeclareLaunchArgument('wheel_radius', default_value='0.05', description='100mm diameter omni wheel radius, m.'),
        DeclareLaunchArgument('wheelbase', default_value='0.52', description='Front/rear wheel centre spacing, m (provisional).'),
        DeclareLaunchArgument('track', default_value='0.48', description='Left/right wheel centre spacing, m (provisional).'),
        DeclareLaunchArgument('max_wheel_speed', default_value='40.0', description='Provisional wheel angular speed limit, rad/s.'),
        OpaqueFunction(function=launch_nodes),
    ])
