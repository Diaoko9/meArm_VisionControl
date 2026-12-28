import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('mearm_control')
    xacro_file = os.path.join(pkg_share, 'urdf', 'mearm_v3.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'mearm.rviz')

    use_gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('rviz')
    use_rsp = LaunchConfiguration('use_rsp')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str,
    )

    home_zeros = {
        'zeros': {
            'base': 1.57079632679,
            'shoulder': 1.57079632679,
            'elbow': 1.57079632679,
            'gripper': 1.57079632679,
        }
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='false',
            description=(
                'false (default): read live /joint_states from Raspi 4. '
                'true: offline mode with local joint_state_publisher_gui sliders.'
            ),
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 viewer',
        ),
        DeclareLaunchArgument(
            'use_rsp',
            default_value='true',
            description='Run robot_state_publisher on this machine from /joint_states',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
            condition=IfCondition(use_rsp),
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[home_zeros],
            condition=IfCondition(use_gui),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz),
        ),
    ])
