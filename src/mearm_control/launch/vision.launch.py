import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mearm_control')
    config_file = os.path.join(pkg_share, 'config', 'mearm_params.yaml')

    device_id = LaunchConfiguration('device_id')
    show_gui = LaunchConfiguration('show_gui')
    calibrate_gui = LaunchConfiguration('calibrate_gui')

    return LaunchDescription([
        DeclareLaunchArgument(
            'device_id',
            default_value='-1',
            description='V4L2 video index (-1 = auto-detect Logitech C270)',
        ),
        DeclareLaunchArgument(
            'show_gui',
            default_value='true',
            description='Open view-only OpenCV detection window (safe from accidental clicks)',
        ),
        DeclareLaunchArgument(
            'calibrate_gui',
            default_value='false',
            description='Enable 4-point mouse click homography calibration in the OpenCV window',
        ),
        Node(
            package='mearm_control',
            executable='camera_driver',
            name='mearm_camera_driver',
            output='screen',
            parameters=[
                config_file,
                {
                    'device_id': device_id,
                    'show_gui': show_gui,
                    'calibrate_gui': calibrate_gui,
                },
            ],
        ),
        Node(
            package='mearm_control',
            executable='pick_and_place',
            name='mearm_pick_and_place',
            output='screen',
            parameters=[config_file],
        ),
    ])
