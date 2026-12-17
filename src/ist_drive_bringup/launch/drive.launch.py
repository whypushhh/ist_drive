from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include_package(package, *, filename=None, condition=None, **arguments):
    launch_file = PathJoinSubstitution([
        FindPackageShare(package), 'launch', filename or f'{package}.launch.py'])
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={'namespace': LaunchConfiguration('namespace'), **arguments}.items(),
        condition=condition,
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        DeclareLaunchArgument('enable_motor', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_gpio', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('sbus_port', default_value='/dev/ttyJoy'),
        DeclareLaunchArgument('motor_port', default_value='/dev/ttyRS485'),
        include_package('radiolink_joy', sbus_port=LaunchConfiguration('sbus_port')),
        include_package('ist_drive_controller'),
        include_package('ist_gpio', filename='gpio_launch.py',
                        automatic_status='true', monitor_motor=LaunchConfiguration('enable_motor'),
                        condition=IfCondition(LaunchConfiguration('enable_gpio'))),
        include_package('mobile_rs485', motor_port=LaunchConfiguration('motor_port'),
                        require_gpio=LaunchConfiguration('enable_gpio'),
                        condition=IfCondition(LaunchConfiguration('enable_motor'))),
    ])
