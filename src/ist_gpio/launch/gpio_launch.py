from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('ist_gpio'), 'config', 'gpio_params.yaml'])),
        DeclareLaunchArgument('log_level', default_value='info'),
        Node(
            package='ist_gpio', executable='ist_gpio_node', name='ist_gpio_node',
            namespace=LaunchConfiguration('namespace'), output='screen',
            parameters=[LaunchConfiguration('params_file')],
            respawn=True, respawn_delay=2.0,
            arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        ),
    ])
