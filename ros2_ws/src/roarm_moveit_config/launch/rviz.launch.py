"""RViz with the MoveIt MotionPlanning panel, for any machine on the same ROS network (e.g. WSL on the PC).

Needs move_group running (on the Jetson):  ros2 launch roarm_moveit_config move_group.launch.py
Then here:                                  ros2 launch roarm_moveit_config rviz.launch.py

RViz needs the kinematics (pick_ik) and SRDF itself so the interactive marker can solve IK locally.
"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('roarm_moveit_config')
    spec = importlib.util.spec_from_file_location('mg', os.path.join(pkg, 'launch', 'move_group.launch.py'))
    mg = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mg)
    cfg = mg.moveit_config()
    return LaunchDescription([
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(pkg, 'rviz', 'moveit.rviz')],
             parameters=[cfg.robot_description, cfg.robot_description_semantic,
                         cfg.robot_description_kinematics, cfg.planning_pipelines,
                         cfg.joint_limits]),
    ])
