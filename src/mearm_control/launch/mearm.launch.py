import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('mearm_control'),
        'config',
        'mearm_params.yaml'
    )

    return LaunchDescription([
        Node(
            package='mearm_control',
            executable='hardware_driver',
            name='mearm_hardware_driver',
            output='screen',
            parameters=[config_file]
        ),
        Node(
            package='mearm_control',
            executable='kinematics_solver',
            name='mearm_kinematics',
            output='screen',
            parameters=[config_file]
        )
    ])
