import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mearm_description'


def tree(src):
    """Install every file under `src` keeping its relative folder."""
    out = []
    for f in glob(os.path.join(src, '**', '*'), recursive=True):
        if os.path.isfile(f):
            out.append((os.path.join('share', package_name, os.path.dirname(f)), [f]))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ] + tree('meshes'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='diaoko',
    maintainer_email='diaoko@todo.todo',
    description='MeArm V3.0 URDF, meshes, RViz and mock hardware',
    license='MIT',
    entry_points={
        'console_scripts': [
            'servo_to_urdf = mearm_description.servo_to_urdf_joint_states:main',
            'mock_hardware = mearm_description.mock_hardware_node:main',
            'gz_servo_bridge = mearm_description.gz_servo_bridge:main',
        ],
    },
)
