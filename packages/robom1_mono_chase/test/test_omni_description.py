"""Verify the launch geometry matches the four fixed omni wheel frames."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import xacro


def test_fixed_omni_geometry_and_legacy_swerve():
    path = Path(get_package_share_directory('robom1_description'))/'urdf'/'robom1.urdf.xacro'
    for model, radius in [('omni', .05), ('swerve', .09)]:
        root = ET.fromstring(xacro.process_file(str(path), mappings={
            'drive_model': model, 'wheel_radius': str(radius)}).toxml())
        for name, angle in [('front_left', 3*math.pi/4), ('front_right', math.pi/4),
                            ('rear_left', -3*math.pi/4), ('rear_right', -math.pi/4)]:
            mount = root.find("joint[@name='"+name+"_steer_joint']")
            assert mount.attrib['type'] == ('fixed' if model == 'omni' else 'continuous')
            if model == 'omni':
                assert abs(float(mount.find('origin').attrib['rpy'].split()[2])-angle) < 1e-10
            wheel = root.find("link[@name='"+name+"_wheel_link']")
            assert abs(float(wheel.find('collision/geometry/cylinder').attrib['radius'])-radius) < 1e-12
            axle = root.find("joint[@name='"+name+"_wheel_joint']/axis")
            assert axle.attrib['xyz'] == '0 1 0'


def test_racket_can_be_omitted_for_camera_capture():
    path = Path(get_package_share_directory('robom1_description'))/'urdf'/'robom1.urdf.xacro'
    root = ET.fromstring(xacro.process_file(str(path), mappings={
        'drive_model':'omni','wheel_radius':'0.05','show_racket':'false'}).toxml())
    assert root.find("link[@name='camera_link']") is not None
    assert root.find("link[@name='racket_handle_link']") is None
    assert root.find("link[@name='racket_head_link']") is None
    assert root.find("joint[@name='racket_swing_joint']") is None
