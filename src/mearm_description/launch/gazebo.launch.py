"""MeArm in Gazebo Harmonic with ros2_control - behaves like the real robot on the ROS side.

  ros2 launch mearm_description gazebo.launch.py              # Gazebo GUI + RViz
  ros2 launch mearm_description gazebo.launch.py gui:=false   # headless physics (CI, SSH)
  ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [40.0, 90.0, 110.0, 12.5, 2.0]}"

Started: gz sim (worlds/mearm_desk.sdf, 3 test cubes), robot spawn, joint_state_broadcaster +
arm_controller, gz_servo_bridge (servo-space driver emulation), mearm_control kinematics_solver,
robot_state_publisher, /clock bridge, optional RViz. Link lengths come from mearm_params.yaml.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    desc = get_package_share_directory('mearm_description')
    params_file = LaunchConfiguration('params_file').perform(context) or os.path.join(
        get_package_share_directory('mearm_control'), 'config', 'mearm_params.yaml')
    with open(params_file) as f:
        kin = yaml.safe_load(f)['mearm_kinematics']['ros__parameters']
    mappings = {k: str(float(kin[k]) / 1000.0) for k in ('L0', 'L1', 'L2', 'L3')}
    # servo zero-offset trims used by kinematics_solver -> the URDF side must remove them too
    trims = {f'trim_{j}_deg': float(kin.get(f'home_{k}_deg', 90.0)) - 90.0
             for j, k in (('base', 'base'), ('shoulder', 'shoulder'), ('elbow', 'elbow'))}
    mappings['sim_gazebo'] = 'true'
    urdf = xacro.process_file(os.path.join(desc, 'urdf', 'mearm.urdf.xacro'), mappings=mappings).toxml()

    gui = LaunchConfiguration('gui').perform(context).lower() in ('1', 'true', 'yes')
    world = os.path.join(desc, 'worlds', 'mearm_desk.sdf')
    gz_args = f"-r {'' if gui else '-s --headless-rendering '}{world}"
    sim = {'use_sim_time': True}

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'mearm', '-z', '0.0'])
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60',
                          '--controller-ros-args', '-r /joint_states:=/mearm/urdf_joint_states'])
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', '--controller-manager-timeout', '60'])

    return [
        # meshes are found through package:// -> make the install share dir visible to Gazebo
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.path.dirname(desc) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str), **sim}],
             remappings=[('joint_states', '/mearm/urdf_joint_states')]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb, arm])),
        Node(package='mearm_description', executable='gz_servo_bridge', name='mearm_hardware_driver',
             output='screen', parameters=[params_file, trims, sim]),
        Node(package='mearm_control', executable='kinematics_solver', name='mearm_kinematics',
             output='screen', parameters=[params_file, sim]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(desc, 'rviz', 'mearm.rviz')],
             parameters=[sim], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='false = headless gz server'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=''),
        OpaqueFunction(function=setup),
    ])
