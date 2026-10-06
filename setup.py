from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'omni_nav360'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='Martin Duračka, Tibor Horcsin',
    maintainer='Martin Duračka',
    maintainer_email='martin.duracka@student.tuke.sk',
    description='360-degree visual navigation of a holonomic robot (ROS 2 + Gazebo)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'generate_world = omni_nav360.core.world_gen:main',
            'panorama_stitcher = omni_nav360.nodes.panorama_stitcher:main',
            'obstacle_detector = omni_nav360.nodes.obstacle_detector:main',
            'occupancy_mapper = omni_nav360.nodes.occupancy_mapper:main',
            'global_planner = omni_nav360.nodes.global_planner:main',
            'holonomic_controller = omni_nav360.nodes.holonomic_controller:main',
            'mission_supervisor = omni_nav360.nodes.mission_supervisor:main',
            'run_trials = omni_nav360.tools.run_trials:main',
        ],
    },
)
