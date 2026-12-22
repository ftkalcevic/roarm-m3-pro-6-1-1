"""MoveIt Servo for Cartesian jogging (roarm_teleop's Cartesian mode). Run with the driver and move_group:

  ros2 launch roarm_moveit_config servo.launch.py end_effector:=rail_gripper   (the same tool as the others)

Twist in on /servo_node/delta_twist_cmds (geometry_msgs/TwistStamped, after /servo_node/switch_command_type
TWIST); joint speeds out on /roarm/servo_velocities (std_msgs/Float64MultiArray). Settings: config/servo.yaml.
Servo moves nothing itself: roarm_teleop forwards its output to the driver's /roarm/jog.
"""
import importlib.util
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = get_package_share_directory('roarm_moveit_config')
# Servo needs an IK solver for twists (it has no Jacobian-only mode). It solves one small step per cycle from the
# current pose, which suits KDL (numerical, tight tolerance). move_group keeps pick_ik (kinematics.yaml).
SERVO_IK = {'robot_description_kinematics': {'arm': {
    'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
    'kinematics_solver_timeout': 0.005,
    'kinematics_solver_search_resolution': 0.005}}}


def moveit_config(end_effector):
    # the same robot model as move_group (its launch file builds it)
    spec = importlib.util.spec_from_file_location('roarm_move_group', os.path.join(PKG, 'launch', 'move_group.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.moveit_config(end_effector)


def setup(context):
    cfg = moveit_config(LaunchConfiguration('end_effector').perform(context))
    with open(os.path.join(PKG, 'config', 'servo.yaml')) as f:
        servo = yaml.safe_load(f)
    return [Node(package='moveit_servo', executable='servo_node', name='servo_node', output='screen',
                 parameters=[servo, {'update_period': 0.02}, SERVO_IK,
                             cfg.robot_description, cfg.robot_description_semantic, cfg.joint_limits])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('end_effector', default_value='roarm_hand',
                              description='tool on the quick release: roarm_hand or rail_gripper'),
        OpaqueFunction(function=setup),
    ])
