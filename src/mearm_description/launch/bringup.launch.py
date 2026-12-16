"""Full MeArm stack: driver (mock or real) + kinematics_solver + URDF/TF + optional RViz.

Link lengths are read from mearm_control/config/mearm_params.yaml (section mearm_kinematics,
in mm) so the IK solver and the URDF can never disagree.

  # laptop, no robot:
  ros2 launch mearm_description bringup.launch.py
  # Raspberry Pi, real servos, headless (open RViz on the laptop, same ROS_DOMAIN_ID):
  ros2 launch mearm_description bringup.launch.py use_mock:=false rviz:=false
  # laptop viewer for a robot running elsewhere on the network:
  ros2 run rviz2 rviz2 -d $(ros2 pkg prefix mearm_description)/share/mearm_description/rviz/mearm.rviz

Then e.g.:
  ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [0.0, 135.0, 30.0, 25.0, 2.0]}"
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    desc = get_package_share_directory('mearm_description')
    params_file = LaunchConfiguration('params_file').perform(context)
    if not params_file:
        params_file = os.path.join(get_package_share_directory('mearm_control'),
                                   'config', 'mearm_params.yaml')
    with open(params_file) as f:
        kin = yaml.safe_load(f)['mearm_kinematics']['ros__parameters']
    mappings = {k: str(float(kin[k]) / 1000.0) for k in ('L0', 'L1', 'L2', 'L3')}
    # servo zero-offset trims used by kinematics_solver -> the URDF side must remove them too
    trims = {f'trim_{j}_deg': float(kin.get(f'home_{k}_deg', 90.0)) - 90.0
             for j, k in (('base', 'base'), ('shoulder', 'shoulder'), ('elbow', 'elbow'))}
    urdf = xacro.process_file(os.path.join(desc, 'urdf', 'mearm.urdf.xacro'),
                              mappings=mappings).toxml()

    use_mock = LaunchConfiguration('use_mock').perform(context).lower() in ('1', 'true', 'yes')
    driver = (Node(package='mearm_description', executable='mock_hardware',
                   name='mearm_hardware_driver', output='screen', parameters=[params_file])
              if use_mock else
              Node(package='mearm_control', executable='hardware_driver',
                   name='mearm_hardware_driver', output='screen', parameters=[params_file]))

    return [
        driver,
        Node(package='mearm_control', executable='kinematics_solver', name='mearm_kinematics',
             output='screen', parameters=[params_file]),
        Node(package='mearm_description', executable='servo_to_urdf', output='screen', parameters=[trims]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}],
             remappings=[('joint_states', '/mearm/urdf_joint_states')]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(desc, 'rviz', 'mearm.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='true',
                              description='true = simulated servos, false = real pigpio driver (RPi)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='defaults to mearm_control/config/mearm_params.yaml'),
        OpaqueFunction(function=setup),
    ])
