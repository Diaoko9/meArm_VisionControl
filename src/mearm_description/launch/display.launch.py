"""Model viewer: URDF + joint sliders + RViz. No hardware, no mearm_control needed.

  ros2 launch mearm_description display.launch.py            # L0/L3 = xacro defaults
  ros2 launch mearm_description display.launch.py L0:=0.072 L3:=0.050   # your measured values (metres)
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    share = get_package_share_directory('mearm_description')
    mappings = {k: LaunchConfiguration(k).perform(context) for k in ('L0', 'L1', 'L2', 'L3')}
    urdf = xacro.process_file(os.path.join(share, 'urdf', 'mearm.urdf.xacro'),
                              mappings=mappings).toxml()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'mearm.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('L0', default_value='0.068', description='desk -> shoulder pivot [m]'),
        DeclareLaunchArgument('L1', default_value='0.080', description='shoulder -> elbow [m]'),
        DeclareLaunchArgument('L2', default_value='0.080', description='elbow -> wrist [m]'),
        DeclareLaunchArgument('L3', default_value='0.058', description='wrist -> jaw centre [m]'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
