from setuptools import setup

setup(
    name='robom1_perception', version='0.1.0', packages=['robom1_perception'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/robom1_perception']),
                ('share/robom1_perception', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='daisuke', maintainer_email='daisuke@example.com',
    description='Camera and 2D LiDAR shuttle position/flight estimation',
    license='Apache-2.0', tests_require=['pytest'],
    entry_points={'console_scripts': [
        'shuttle_estimator = robom1_perception.node:main',
        'shuttle_evaluator = robom1_perception.evaluator:main']},
)
