"""MoveIt move_group for the custom RoArm-M3, driving roarm_driver's FollowJointTrajectory and GripperCommand actions.

Start the arm first:  ros2 launch roarm_driver roarm.launch.py enable_commands:=true
Then:                 ros2 launch roarm_moveit_config move_group.launch.py
With another tool:    ros2 launch roarm_moveit_config move_group.launch.py end_effector:=rail_gripper
                      (the same end_effector as the driver's launch)
RViz (MotionPlanning panel) can run on another machine on the same network and ROS domain.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config(end_effector='roarm_hand'):
    urdf = os.path.join(get_package_share_directory('roarm_description'), 'urdf', 'roarm_m3_custom.urdf.xacro')
    tool = {'end_effector': end_effector}
    return (MoveItConfigsBuilder('simple_robot', package_name='roarm_moveit_config')
            .robot_description(file_path=urdf, mappings=tool)
            .robot_description_semantic(file_path='config/roarm_m3_custom.srdf.xacro', mappings=tool)
            .robot_description_kinematics(file_path='config/kinematics.yaml')
            .joint_limits(file_path='config/joint_limits.yaml')
            .trajectory_execution(file_path='config/moveit_controllers.yaml')
            .planning_pipelines(pipelines=['ompl'])
            .moveit_cpp(file_path='config/moveit_cpp.yaml')
            .to_moveit_configs())


def setup(context):
    cfg = moveit_config(LaunchConfiguration('end_effector').perform(context))
    return [
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[cfg.to_dict(), {'publish_robot_description_semantic': True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('end_effector', default_value='roarm_hand',
                              description='tool on the quick release: roarm_hand or rail_gripper'),
        OpaqueFunction(function=setup),
    ])
