#!/usr/bin/env python3
"""Send a FollowJointTrajectory goal to the driver and report feedback and the result.

Usage:
  traj_test.py [--action arm_controller/follow_joint_trajectory] [--cancel-after S] [--velocities]
               [--path-tol RAD] [--goal-tol RAD] joints  t1:p1,p2,...  t2:p1,p2,...  ...

  joints       comma-separated joint names, e.g. shoulder_rotate,elbow_rotate
  t:positions  a waypoint: time from start (s) and one position (rad, URDF) per joint
  --velocities also send velocities at the waypoints (estimated, zero at both ends), as MoveIt does
  --cancel-after S   cancel the goal S seconds after it is accepted

Example (the arm moves; keep clear):
  traj_test.py shoulder_rotate,elbow_rotate 1.0:0.12,1.40 2.0:0.25,1.22 4.0:0.0,1.5708
"""
import argparse
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from trajectory_msgs.msg import JointTrajectoryPoint

CODES = {0: 'SUCCESSFUL', -1: 'INVALID_GOAL', -2: 'INVALID_JOINTS', -3: 'OLD_HEADER_TIMESTAMP',
         -4: 'PATH_TOLERANCE_VIOLATED', -5: 'GOAL_TOLERANCE_VIOLATED'}
STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('joints')
    ap.add_argument('points', nargs='+')
    ap.add_argument('--action', default='arm_controller/follow_joint_trajectory')
    ap.add_argument('--cancel-after', type=float, default=0.0)
    ap.add_argument('--velocities', action='store_true')
    ap.add_argument('--path-tol', type=float, default=0.0)
    ap.add_argument('--goal-tol', type=float, default=0.0)
    a = ap.parse_args()
    names = a.joints.split(',')
    pts = []
    for s in a.points:
        t, ps = s.split(':')
        pos = [float(x) for x in ps.split(',')]
        if len(pos) != len(names):
            sys.exit(f'{s}: need {len(names)} positions')
        pts.append((float(t), pos))

    rclpy.init()
    n = Node('traj_test')
    cli = ActionClient(n, FollowJointTrajectory, a.action)
    if not cli.wait_for_server(timeout_sec=5):
        sys.exit(f'no action server {a.action}: is the driver running with enable_commands:=true?')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = names
    for i, (t, pos) in enumerate(pts):
        p = JointTrajectoryPoint(positions=pos, time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9)))
        if a.velocities:
            if i == len(pts) - 1:
                p.velocities = [0.0] * len(names)
            else:
                t0, p0 = pts[i - 1] if i > 0 else (0.0, pos)
                t1, p1 = pts[i + 1]
                p.velocities = [(y - x) / (t1 - t0) if i > 0 else 0.0 for x, y in zip(p0, p1)]
        goal.trajectory.points.append(p)
    if a.path_tol > 0:
        goal.path_tolerance = [JointTolerance(name=j, position=a.path_tol) for j in names]
    if a.goal_tol > 0:
        goal.goal_tolerance = [JointTolerance(name=j, position=a.goal_tol) for j in names]

    last = [0.0]
    t_start = time.monotonic()

    def on_fb(msg):
        f = msg.feedback
        if time.monotonic() - last[0] >= 0.5:
            last[0] = time.monotonic()
            err = ', '.join(f'{j} {e:+.4f}' for j, e in zip(f.joint_names, f.error.positions))
            print(f'  {time.monotonic() - t_start:5.2f} s  error (desired - actual): {err}')

    fut = cli.send_goal_async(goal, feedback_callback=on_fb)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
    gh = fut.result()
    if gh is None or not gh.accepted:
        sys.exit('goal rejected')
    print('goal accepted')
    res_fut = gh.get_result_async()
    if a.cancel_after > 0:
        end = time.monotonic() + a.cancel_after
        while time.monotonic() < end and not res_fut.done():
            rclpy.spin_once(n, timeout_sec=0.02)
        if not res_fut.done():
            print(f'cancelling after {a.cancel_after} s')
            cf = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(n, cf, timeout_sec=5)
    rclpy.spin_until_future_complete(n, res_fut, timeout_sec=120)
    r = res_fut.result()
    print(f'status {STATUS.get(r.status, r.status)}, error_code {CODES.get(r.result.error_code, r.result.error_code)}: '
          f'{r.result.error_string}  ({time.monotonic() - t_start:.2f} s)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
