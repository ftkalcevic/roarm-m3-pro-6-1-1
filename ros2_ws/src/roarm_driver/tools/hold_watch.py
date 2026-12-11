#!/usr/bin/env python3
"""Watch one joint holding still: print each position change, then the range and the number of jumps.

Usage: hold_watch.py <joint> [seconds=30]
"""
import sys, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
joint = sys.argv[1]; dur = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
rclpy.init(); n = Node('hold_watch'); tr = []
def cb(m):
    if joint in m.name:
        k = m.name.index(joint); tr.append((time.monotonic(), m.position[k], m.effort[k] if m.effort else 0.0))
n.create_subscription(JointState, 'joint_states', cb, 50)
end = time.monotonic() + dur
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
if not tr:
    print('no joint_states'); sys.exit(1)
t0 = tr[0][0]; last = None; changes = 0
print(f'{joint}: t(s) position(rad) load   (printed on each change)')
for t, x, l in tr:
    if last is None or abs(x - last) > 0.0005:
        print(f'  {t-t0:5.1f}  {x:+.4f}  {l:5.0f}'); changes += last is not None; last = x
xs = [x for _, x, _ in tr]; ls = [l for _, _, l in tr]
print(f'range {min(xs):+.4f}..{max(xs):+.4f} ({(max(xs)-min(xs))*57.2958:.2f} deg), '
      f'{changes} position changes in {dur:.0f}s, load {min(ls):.0f}..{max(ls):.0f}')
rclpy.shutdown()
