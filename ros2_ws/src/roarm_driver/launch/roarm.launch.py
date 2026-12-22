"""Driver + robot_state_publisher (+ foxglove_bridge).

ros2 launch roarm_driver roarm.launch.py                       # custom arm, read-only
ros2 launch roarm_driver roarm.launch.py model:=roarm_m3       # stock arm
ros2 launch roarm_driver roarm.launch.py enable_commands:=true # accept /roarm/joint_command
ros2 launch roarm_driver roarm.launch.py end_effector:=rail_gripper   # the tool on the quick release
ros2 launch roarm_driver roarm.launch.py enable_commands:=true teleop:=true   # + the HID controller (config/teleop.yaml)

The model is urdf/<model>.urdf.xacro, expanded with end_effector, or urdf/<model>.urdf if there is no xacro.
"""
import os

import xacro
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
    path = os.path.join(desc, 'urdf', model + '.urdf.xacro')
    end_effector = LaunchConfiguration('end_effector').perform(context)
    if os.path.exists(path):
        urdf = xacro.process_file(path, mappings={'end_effector': end_effector}).toxml()
    else:
        with open(os.path.join(desc, 'urdf', model + '.urdf')) as f:
            urdf = f.read()
    return [
        Node(package='roarm_driver', executable='driver', output='screen', parameters=[{
            'port': LaunchConfiguration('port'),
            'joint_map': os.path.join(drv, 'config', model + '.yaml'),
            'end_effector': end_effector if os.path.exists(path) else '',   # gripper settings and homing
            'enable_commands': LaunchConfiguration('enable_commands'),
            'speed': LaunchConfiguration('speed'),
            'servo_i': LaunchConfiguration('servo_i'),
        }]),
        Node(package='roarm_driver', executable='teleop', output='screen', parameters=[{
            'config': os.path.join(drv, 'config', 'teleop.yaml'),
            'joint_map': os.path.join(drv, 'config', model + '.yaml'),
            'end_effector': end_effector if os.path.exists(path) else '',
        }], condition=IfCondition(LaunchConfiguration('teleop'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='foxglove_bridge', executable='foxglove_bridge',
             condition=IfCondition(LaunchConfiguration('foxglove'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='roarm_m3_custom'),
        DeclareLaunchArgument('end_effector', default_value='roarm_hand',
                              description='tool on the quick release: roarm_hand or rail_gripper (roarm_description/urdf/end_effectors)'),
        DeclareLaunchArgument('port', default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_4e27631a427fef11ae151c1cedd322a4-if00-port0'),
        DeclareLaunchArgument('enable_commands', default_value='false'),
        DeclareLaunchArgument('speed', default_value='200'),
        DeclareLaunchArgument('servo_i', default_value='0',
                              description='servo I gain set on shoulder/elbow at start (with P=32); -1 keeps the firmware gains (P=16 I=4)'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='start roarm_teleop (HID controller; needs enable_commands:=true)'),
        OpaqueFunction(function=setup),
    ])
