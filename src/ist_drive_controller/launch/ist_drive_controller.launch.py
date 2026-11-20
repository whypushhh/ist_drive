from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('ist_drive_controller'), 'config', 'controller.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        Node(
            package='ist_drive_controller',
            executable='drive_controller',
            name='drive_controller',
            namespace=LaunchConfiguration('namespace'),
            parameters=[config],
            output='screen',
        ),
    ])
