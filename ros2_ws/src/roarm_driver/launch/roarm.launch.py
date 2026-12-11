"""Driver + robot_state_publisher (+ foxglove_bridge).

ros2 launch roarm_driver roarm.launch.py                       # custom arm, read-only
ros2 launch roarm_driver roarm.launch.py model:=roarm_m3       # stock arm
ros2 launch roarm_driver roarm.launch.py enable_commands:=true # accept /roarm/joint_command
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    model = LaunchConfiguration('model').perform(context)
    desc = get_package_share_directory('roarm_description')
    drv = get_package_share_directory('roarm_driver')
    with open(os.path.join(desc, 'urdf', model + '.urdf')) as f:
        urdf = f.read()
    return [
        Node(package='roarm_driver', executable='driver', output='screen', parameters=[{
            'port': LaunchConfiguration('port'),
            'joint_map': os.path.join(drv, 'config', model + '.yaml'),
            'enable_commands': LaunchConfiguration('enable_commands'),
            'speed': LaunchConfiguration('speed'),
            'servo_i': LaunchConfiguration('servo_i'),
        }]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='foxglove_bridge', executable='foxglove_bridge',
             condition=IfCondition(LaunchConfiguration('foxglove'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='roarm_m3_custom'),
        DeclareLaunchArgument('port', default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_4e27631a427fef11ae151c1cedd322a4-if00-port0'),
        DeclareLaunchArgument('enable_commands', default_value='false'),
        DeclareLaunchArgument('speed', default_value='200'),
        DeclareLaunchArgument('servo_i', default_value='0',
                              description='servo I gain set on shoulder/elbow at start (with P=32); -1 keeps the firmware gains (P=16 I=4)'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        OpaqueFunction(function=setup),
    ])
