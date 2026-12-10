from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('ist_gpio'), 'config', 'gpio_params.yaml'])),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('automatic_status', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('monitor_motor', default_value='true', choices=['true', 'false']),
        Node(
            package='ist_gpio', executable='ist_gpio_node', name='ist_gpio_node',
            namespace=LaunchConfiguration('namespace'), output='screen',
            parameters=[LaunchConfiguration('params_file'), {
                'automatic_status': ParameterValue(LaunchConfiguration('automatic_status'), value_type=bool),
                'monitor_motor': ParameterValue(LaunchConfiguration('monitor_motor'), value_type=bool),
            }],
            respawn=True, respawn_delay=2.0,
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        ),
    ])
