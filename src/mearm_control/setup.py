from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'mearm_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'plc'), glob('plc/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='diaoko',
    maintainer_email='diaoko@todo.todo',
    description='Modular ROS 2 Control, Kinematics, Vision & URDF Package for MeArm v3',
    license='MIT',
    entry_points={
        'console_scripts': [
            'hardware_driver = mearm_control.hardware_driver_node:main',
            'kinematics_solver = mearm_control.kinematics_node:main',
            'cli_commander = mearm_control.cli_commander_node:main',
            'camera_driver = mearm_control.camera_driver_node:main',
            'pick_and_place = mearm_control.pick_and_place_node:main',
            'plc_bridge = mearm_control.plc_bridge_node:main',
        ],
    },
)
