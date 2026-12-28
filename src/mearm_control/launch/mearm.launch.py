import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('mearm_control')
    config_file = os.path.join(pkg_share, 'config', 'mearm_params.yaml')
    urdf_file = os.path.join(pkg_share, 'urdf', 'mearm_v3.urdf')

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    use_rsp = LaunchConfiguration('use_rsp')
    use_camera = LaunchConfiguration('use_camera')
    use_foxglove = LaunchConfiguration('use_foxglove')
    foxglove_port = LaunchConfiguration('foxglove_port')
    use_plc = LaunchConfiguration('use_plc')
    plc_ip = LaunchConfiguration('plc_ip')
    plc_sim = LaunchConfiguration('plc_sim')

    # Foxglove needs robot_state_publisher on the Raspi to broadcast /tf & /robot_description
    start_rsp = PythonExpression([
        "'", use_rsp, "'.lower() == 'true' or '", use_foxglove, "'.lower() == 'true'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rsp',
            default_value='false',
            description=(
                'false when viewing with Laptop RViz display.launch.py; '
                'auto-enabled when use_foxglove:=true.'
            ),
        ),
        DeclareLaunchArgument(
            'use_camera',
            default_value='false',
            description='Launch Logitech C270 camera_driver & pick_and_place on this machine',
        ),
        DeclareLaunchArgument(
            'use_foxglove',
            default_value='false',
            description='Start foxglove_bridge WebSocket server for Windows 11 Foxglove Studio',
        ),
        DeclareLaunchArgument(
            'foxglove_port',
            default_value='8765',
            description='WebSocket port for foxglove_bridge',
        ),
        DeclareLaunchArgument(
            'use_plc',
            default_value='false',
            description='Start Siemens S7-1200 Snap7 PLC bridge node (DB100)',
        ),
        DeclareLaunchArgument(
            'plc_ip',
            default_value='192.168.0.1',
            description='IP address of the physical Siemens S7-1200 PLC',
        ),
        DeclareLaunchArgument(
            'plc_sim',
            default_value='false',
            description='Run PLC bridge in virtual DB100 simulation mode (no physical PLC needed)',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
            condition=IfCondition(start_rsp),
        ),
        Node(
            package='mearm_control',
            executable='hardware_driver',
            name='mearm_hardware_driver',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='mearm_control',
            executable='kinematics_solver',
            name='mearm_kinematics',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='mearm_control',
            executable='camera_driver',
            name='mearm_camera_driver',
            output='screen',
            parameters=[config_file],
            condition=IfCondition(use_camera),
        ),
        Node(
            package='mearm_control',
            executable='pick_and_place',
            name='mearm_pick_and_place',
            output='screen',
            parameters=[config_file],
            condition=IfCondition(use_camera),
        ),
        Node(
            package='mearm_control',
            executable='plc_bridge',
            name='mearm_plc_bridge',
            output='screen',
            parameters=[
                config_file,
                {
                    'plc_ip': plc_ip,
                    'sim_mode': ParameterValue(plc_sim, value_type=bool),
                },
            ],
            condition=IfCondition(use_plc),
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': ParameterValue(foxglove_port, value_type=int),
                'send_buffer_limit': 10000000,
                'use_compression': False,
            }],
            condition=IfCondition(use_foxglove),
        ),
    ])
