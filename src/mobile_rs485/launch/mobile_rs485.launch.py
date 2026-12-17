from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_motor(context):
    parameters = [PathJoinSubstitution([FindPackageShare('mobile_rs485'), 'config', 'motor.yaml'])]
    parameters.append({'require_gpio': LaunchConfiguration('require_gpio').perform(context) == 'true'})
    port = LaunchConfiguration('motor_port').perform(context)
    if port:
        parameters.append({'port': port})
    return [Node(
        package='mobile_rs485',
        executable='mobile_rs485_node',
        name='mobile_rs485',
        namespace=LaunchConfiguration('namespace'),
        parameters=parameters,
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        DeclareLaunchArgument('motor_port', default_value=''),
        DeclareLaunchArgument('require_gpio', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start_motor),
    ])
