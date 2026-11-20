import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_nodes(context):
    config_dir = os.path.join(get_package_share_directory('ist_drive_bringup'), 'config')
    namespace = LaunchConfiguration('namespace').perform(context)

    def node(package, executable, name, yaml, port_arg=None):
        params = [os.path.join(config_dir, yaml)]
        if port_arg:
            port = LaunchConfiguration(port_arg).perform(context)
            if port:
                params.append({'port': port})
        return Node(package=package, executable=executable, name=name, namespace=namespace,
                    parameters=params, output='screen')

    nodes = [
        node('radiolink_joy', 'radiolink_joy_node', 'radiolink_joy', 'radiolink.yaml', 'sbus_port'),
        node('ist_drive_controller', 'drive_controller', 'drive_controller', 'controller.yaml'),
    ]
    if LaunchConfiguration('enable_motor').perform(context) == 'true':
        nodes.append(node('mobile_rs485', 'mobile_rs485_node', 'mobile_rs485', 'motor.yaml', 'motor_port'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='ist_robotics'),
        DeclareLaunchArgument('enable_motor', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sbus_port', default_value=''),
        DeclareLaunchArgument('motor_port', default_value=''),
        OpaqueFunction(function=start_nodes),
    ])
