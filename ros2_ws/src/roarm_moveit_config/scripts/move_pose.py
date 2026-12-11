#!/usr/bin/env python3
"""Move the RoArm's hand to a pose with MoveIt, executed through roarm_driver.

Usage (the arm must be running: ros2 launch roarm_driver roarm.launch.py enable_commands:=true):
  move_pose.py --where                          print the hand's current pose (hand_link in base_link)
  move_pose.py X Y Z                            move the hand to a position (metres, base_link frame),
                                                keeping the arm's posture as close to the current one as it can
  move_pose.py X Y Z ROLL PITCH YAW [--deg]     position and orientation (radians, or degrees with --deg)
  move_pose.py --named home                     a named arm pose from the SRDF
  move_pose.py --gripper open|closed|RAD        open or close the gripper (0 = closed)
Options:
  --plan-only        plan and report, don't move
  --speed F          velocity/acceleration scaling, 0.05-1.0 (default 0.5 of the joint limits)
  --floor M          keep every part of the arm and gripper above this height (metres above the bottom of the
                     base, default 0.01): a floor box in the planning scene, plus a check of the finished plan

The pose is for hand_link's origin (on the wrist-roll axis), not the gripper fingertips (about 0.12 m further).
The goal joint angles are solved here, starting from the current posture, so the arm makes the smallest move
that reaches the target; MoveIt then plans the path to them. The URDF's collision meshes keep the arm off itself;
the floor is added as a collision box (allowed to touch base_link only), and the bounding-box floor check of the
finished plan stays as a second guard.
"""
import argparse
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_configs_utils import MoveItConfigsBuilder

GROUP, TIP = 'arm', 'hand_link'
# position solving: how willing each joint is to move (the elbow roll and wrist roll barely change position)
IK_WEIGHT = {'base_rotate': 1.0, 'shoulder_rotate': 1.0, 'elbow_rotate': 1.0, 'elbow_roll': 0.2,
             'wrist_rotate': 1.0, 'wrist_roll': 0.1}


def urdf_path():
    return os.path.join(get_package_share_directory('roarm_description'), 'urdf', 'roarm_m3_custom.urdf')


def moveit_config():
    return (MoveItConfigsBuilder('simple_robot', package_name='roarm_moveit_config')
            .robot_description(file_path=urdf_path())
            .robot_description_semantic(file_path='config/roarm_m3_custom.srdf')
            .robot_description_kinematics(file_path='config/kinematics.yaml')
            .joint_limits(file_path='config/joint_limits.yaml')
            .trajectory_execution(file_path='config/moveit_controllers.yaml')
            .planning_pipelines(pipelines=['ompl'])
            .moveit_cpp(file_path='config/moveit_cpp.yaml')
            .to_moveit_configs())


def _rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def read_urdf():
    """Joint limits, and each moving link's bounding box corners (in the link frame) from its visual mesh."""
    root = ET.parse(urdf_path()).getroot()
    share = get_package_share_directory('roarm_description')
    limits = {}
    for j in root.iter('joint'):
        lim = j.find('limit')
        if lim is not None:
            limits[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))
    boxes = {}
    for link in root.iter('link'):
        v = link.find('visual')
        if v is None or link.get('name') in ('base_link', 'shoulder_link'):
            continue
        o, m = v.find('origin'), v.find('geometry/mesh')
        xyz = np.array([float(x) for x in (o.get('xyz') if o is not None else '0 0 0').split()])
        rpy = [float(x) for x in (o.get('rpy') if o is not None else '0 0 0').split()]
        scale = np.array([float(x) for x in m.get('scale', '1 1 1').split()])
        data = open(m.get('filename').replace('package://roarm_description', share), 'rb').read()
        n = int.from_bytes(data[80:84], 'little')
        tri = np.frombuffer(data, dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]), count=n, offset=84)
        pts = (tri['v'].reshape(-1, 3) * scale) @ _rpy_matrix(*rpy).T + xyz
        lo, hi = pts.min(0), pts.max(0)
        boxes[link.get('name')] = np.array([[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                                            for z in (lo[2], hi[2])])
    return limits, boxes


def lowest_point(state, boxes):
    state.update()
    low, where = 1e9, None
    for link, corners in boxes.items():
        z = (np.asarray(state.get_global_link_transform(link)) @ corners.T)[2].min()
        if z < low:
            low, where = z, link
    return low, where


def rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def hand_pose(state):
    state.update()
    T = np.asarray(state.get_global_link_transform(TIP))
    r = math.atan2(T[2][1], T[2][2])
    p = math.asin(max(-1.0, min(1.0, -T[2][0])))
    yw = math.atan2(T[1][0], T[0][0])
    return T[:3, 3].copy(), T[:3, :3].copy(), (r, p, yw)


def print_pose(state, names, label):
    xyz, _, (r, p, yw) = hand_pose(state)
    joints = {n: round(float(v), 4) for n, v in zip(names, state.get_joint_group_positions(GROUP))}
    print(f'{label}: hand at x={xyz[0]:.4f} y={xyz[1]:.4f} z={xyz[2]:.4f} m, roll={math.degrees(r):.1f} '
          f'pitch={math.degrees(p):.1f} yaw={math.degrees(yw):.1f} deg\n  joints {joints}', flush=True)


def solve_position(state, names, limits, target, tol=0.0005, iters=400):
    """Damped least squares on the hand position only, from the current posture: the smallest (weighted)
    joint move that puts hand_link's origin at target. Returns the joint list, or None."""
    q = np.array(state.get_joint_group_positions(GROUP), dtype=float)
    W = np.diag([IK_WEIGHT.get(n, 1.0) for n in names])
    lo = np.array([limits[n][0] for n in names])
    hi = np.array([limits[n][1] for n in names])
    target = np.asarray(target, dtype=float)
    lam = 0.01
    for _ in range(iters):
        state.set_joint_group_positions(GROUP, q.tolist())
        state.update()
        e = target - hand_pose(state)[0]
        if np.linalg.norm(e) < tol:
            return q.tolist()
        J = np.asarray(state.get_jacobian(GROUP, np.zeros(3)))[:3]
        dq = W @ J.T @ np.linalg.solve(J @ W @ J.T + lam * lam * np.eye(3), e)
        step = np.abs(dq).max()
        if step > 0.1:
            dq *= 0.1 / step
        q = np.clip(q + dq, lo, hi)
    return None


def add_floor(scene, top):
    """A floor box whose top is `top` m above the base's bottom, in the planning scene. base_link sits on it, so
    that pair is allowed."""
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive
    co = CollisionObject()
    co.header.frame_id = 'base_link'
    co.id = 'floor'
    box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2.0, 2.0, 0.1])
    at = Pose()
    at.position.z = top - 0.05
    at.orientation.w = 1.0
    co.primitives, co.primitive_poses, co.operation = [box], [at], CollisionObject.ADD
    with scene.read_write() as s:
        s.apply_collision_object(co)
        s.allowed_collision_matrix.set_entry('floor', 'base_link', True)


ACTIONS = {GROUP: ('arm_controller/follow_joint_trajectory', 'control_msgs.action.FollowJointTrajectory'),
           'gripper': ('gripper_controller/gripper_cmd', 'control_msgs.action.GripperCommand')}


def wait_for_action(spec, timeout=5.0):
    from importlib import import_module
    from rclpy.action import ActionClient
    name, typ = spec
    mod, cls = typ.rsplit('.', 1)
    node = rclpy.create_node('move_pose_wait')
    client = ActionClient(node, getattr(import_module(mod), cls), name)
    ok = client.wait_for_server(timeout_sec=timeout)
    client.destroy()
    node.destroy_node()
    time.sleep(0.5)
    if not ok:
        print(f'warning: {name} not found after {timeout} s (is the driver running with enable_commands?)')


def finish(robot=None, code=0):
    """MoveItPy can crash on interpreter exit; shut it down explicitly and leave without running finalizers."""
    sys.stdout.flush()
    try:
        if robot is not None:
            robot.shutdown()
    finally:
        os._exit(code)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pose', nargs='*', type=float)
    ap.add_argument('--where', action='store_true')
    ap.add_argument('--named')
    ap.add_argument('--gripper')
    ap.add_argument('--deg', action='store_true')
    ap.add_argument('--plan-only', action='store_true')
    ap.add_argument('--speed', type=float, default=0.5)
    ap.add_argument('--floor', type=float, default=0.01)
    a = ap.parse_args()
    if len(a.pose) not in (0, 3, 6):
        sys.exit('give X Y Z, or X Y Z ROLL PITCH YAW')
    if not 0.05 <= a.speed <= 1.0:
        sys.exit('--speed must be 0.05-1.0')
    if not (a.where or a.named or a.gripper or a.pose):
        sys.exit(__doc__)
    limits, boxes = read_urdf()

    rclpy.init()
    robot = MoveItPy(node_name='move_pose', config_dict=moveit_config().to_dict())
    model = robot.get_robot_model()
    names = model.get_joint_model_group(GROUP).active_joint_model_names
    scene = robot.get_planning_scene_monitor()
    add_floor(scene, a.floor)

    def current():
        st = RobotState(model)
        st.set_to_default_values()
        with scene.read_only() as s:
            for g in (GROUP, 'gripper'):
                st.set_joint_group_positions(g, s.current_state.get_joint_group_positions(g))
        st.update()
        return st

    now = current()
    print_pose(now, names, 'now')
    if a.where:
        low, link = lowest_point(now, boxes)
        print(f'  lowest point {low:.3f} m ({link})')
        finish(robot)

    group = 'gripper' if a.gripper else GROUP
    comp = robot.get_planning_component(group)
    comp.set_start_state_to_current_state()
    if a.gripper:
        goal = current()
        if a.gripper in ('open', 'closed'):
            comp.set_goal_state(configuration_name=a.gripper)
        else:
            goal.set_joint_group_positions('gripper', [float(a.gripper)])
            comp.set_goal_state(robot_state=goal)
    elif a.named:
        comp.set_goal_state(configuration_name=a.named)
    else:
        goal = current()
        if len(a.pose) == 3:
            q = solve_position(goal, names, limits, a.pose)
            if q is None:
                print(f'cannot reach {a.pose} (out of reach or outside the joint limits)')
                finish(robot, 1)
            goal.set_joint_group_positions(GROUP, q)
        else:
            x, y, z, r, p, yw = a.pose
            if a.deg:
                r, p, yw = map(math.radians, (r, p, yw))
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            (pose.orientation.x, pose.orientation.y, pose.orientation.z,
             pose.orientation.w) = rpy_to_quat(r, p, yw)
            if not goal.set_from_ik(GROUP, pose, TIP, 0.5):
                print('no joint solution for that pose (out of reach, or orientation not achievable)')
                finish(robot, 1)
            xyz, R, _ = hand_pose(goal)
            want = _rpy_matrix(r, p, yw)
            ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R.T @ want) - 1) / 2))))
            off = np.linalg.norm(xyz - np.array([x, y, z]))
            if off > 0.002 or ang > 2.0:
                print(f'closest solution is {off * 1000:.1f} mm / {ang:.1f} deg off the requested pose; not moving')
                finish(robot, 1)
        with scene.read_only() as s:
            if s.is_state_colliding(goal, GROUP, True):
                print('goal puts the arm in collision with itself or the floor (see the log for the links); not moving')
                finish(robot, 1)
        low, link = lowest_point(goal, boxes)
        if low < a.floor:
            print(f'goal puts {link} at {low:.3f} m, below the floor ({a.floor} m); not moving')
            finish(robot, 1)
        comp.set_goal_state(robot_state=goal)

    params = PlanRequestParameters(robot, 'ompl_rrtc')
    params.max_velocity_scaling_factor = a.speed
    params.max_acceleration_scaling_factor = a.speed
    result = comp.plan(single_plan_parameters=params)
    if not result:
        print('no plan found')
        finish(robot, 1)
    traj = result.trajectory
    msg = traj.get_robot_trajectory_msg().joint_trajectory
    print(f'plan: {len(msg.points)} points, {traj.duration:.2f} s')

    # floor check along the whole path
    check = current()
    low, link, at = 1e9, None, 0.0
    for pt in msg.points:
        for g in (GROUP, 'gripper'):
            jn = model.get_joint_model_group(g).active_joint_model_names
            if all(n in msg.joint_names for n in jn):
                pos = dict(zip(msg.joint_names, pt.positions))
                check.set_joint_group_positions(g, [pos[n] for n in jn])
        z, l = lowest_point(check, boxes)
        if z < low:
            low, link, at = z, l, pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
    if group == GROUP:
        print_pose(check, names, 'plan ends')
    print(f'  lowest point on the path {low:.3f} m ({link}, at {at:.2f} s)')
    if low < a.floor:
        print(f'path takes {link} below the floor ({a.floor} m); not moving')
        finish(robot, 1)
    if a.plan_only:
        finish(robot)

    # Each run is a new process: give ROS discovery time to find the driver's action before sending, and retry
    # if MoveIt still reports the action server as not connected (nothing has been sent to the arm then).
    wait_for_action(ACTIONS[group])
    before = list(current().get_joint_group_positions(group))
    for attempt in range(3):
        status = robot.execute(traj, controllers=[])
        moved = max(abs(x - y) for x, y in zip(before, current().get_joint_group_positions(group)))
        if status.status != 'ABORTED' or moved > 0.01:
            break
        print('execute: not sent (action server not connected yet), retrying', flush=True)
        time.sleep(1.5)
    print(f'execute: {status.status}')
    print_pose(current(), names, 'after')
    finish(robot, 0 if status.status == 'SUCCEEDED' else 1)


if __name__ == '__main__':
    main()
