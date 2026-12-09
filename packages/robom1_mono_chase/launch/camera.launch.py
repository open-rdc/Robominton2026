"""Real monocular input. Motion disabled and command topic isolated by default.

External ROS camera driver can supply Image/CameraInfo, or enable the optional
OpenCV source with capture:=true calibration:=/absolute/path/to/camera.yaml.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('robom1_mono_chase'))
    image, info = LaunchConfiguration('image_topic'), LaunchConfiguration('info_topic')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('debug', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('info_topic', default_value='/camera/camera_info'),
        DeclareLaunchArgument('cmd_topic', default_value='/mono_chase/cmd_vel'),
        DeclareLaunchArgument('enable_motion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('color', default_value='white', choices=['white', 'orange']),
        DeclareLaunchArgument('capture', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('device', default_value='/dev/video0'),
        DeclareLaunchArgument('calibration', default_value=''),
        DeclareLaunchArgument('camera_frame', default_value='camera_optical_frame'),
        Node(package='robom1_mono_chase', executable='usb_camera',
             condition=IfCondition(LaunchConfiguration('capture')),
             parameters=[{'device': LaunchConfiguration('device'),
                          'calibration': LaunchConfiguration('calibration'),
                          'frame_id': LaunchConfiguration('camera_frame')}],
             remappings=[('camera/image_raw', image), ('camera/camera_info', info)], output='screen'),
        Node(package='robom1_mono_chase', executable='mono_chase',
             parameters=[str(share/'config'/'chase.yaml'),
                         {'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
                          'ball_color': LaunchConfiguration('color'),
                          'publish_debug': ParameterValue(LaunchConfiguration('debug'), value_type=bool)}],
             remappings=[('camera/image_raw', image), ('camera/camera_info', info),
                         ('cmd_vel', LaunchConfiguration('cmd_topic'))], output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(share/'rviz'/'camera.rviz')], output='screen'),
    ])
