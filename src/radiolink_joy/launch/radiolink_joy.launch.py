from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_receiver(context):
    parameters = [PathJoinSubstitution([FindPackageShare('radiolink_joy'), 'config', 'radiolink.yaml'])]
    port = LaunchConfiguration('sbus_port').perform(context)
    if port:
        parameters.append({'port': port})
    return [Node(
        package='radiolink_joy',
        executable='radiolink_joy_node',
        name='radiolink_joy',
        namespace=LaunchConfiguration('namespace'),
        parameters=parameters,
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        DeclareLaunchArgument('sbus_port', default_value=''),
        OpaqueFunction(function=start_receiver),
    ])
