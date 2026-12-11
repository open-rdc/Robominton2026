from glob import glob
from setuptools import setup

name = 'robom1_mono_chase'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+name]),
                  ('share/'+name, ['package.xml']),
                  ('share/'+name+'/launch', glob('launch/*.launch.py')),
                  ('share/'+name+'/config', glob('config/*.yaml')),
                  ('share/'+name+'/rviz', glob('rviz/*.rviz'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='daisuke', maintainer_email='daisuke@example.com',
      description='Lightweight monocular ball approach', license='Apache-2.0',
      tests_require=['pytest'], entry_points={'console_scripts': [
          'mono_chase = robom1_mono_chase.node:main',
          'camera_fixture = robom1_mono_chase.fixture:main',
          'world_detection_bridge = robom1_mono_chase.world_bridge:main',
          'world_camera_api = robom1_mono_chase.world_api:main',
          'ball_camera_api = robom1_mono_chase.camera_api:main',
          'usb_camera = robom1_mono_chase.usb_camera:main']})
