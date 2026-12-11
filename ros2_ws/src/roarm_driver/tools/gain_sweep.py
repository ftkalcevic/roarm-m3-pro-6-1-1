#!/usr/bin/env python3
"""Measure a joint's steady error and jitter at a held pose for several servo gain settings.

Needs the driver running with enable_commands:=true and the arm holding still.
Usage: gain_sweep.py <joint> <target_rad> "p,i" ["p,i" ...]
  e.g. gain_sweep.py shoulder_rotate 0.0 16,0 16,2 16,4 24,0 32,0
Restores the joint's previous P and I at the end (also restored by any reboot).
"""
import statistics, sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from roarm_msgs.srv import ServoRegister, SetGains

joint, target = sys.argv[1], float(sys.argv[2])
settings = [tuple(int(x) for x in a.split(',')) for a in sys.argv[3:]]
rclpy.init()
n = Node('gain_sweep')
samples = []
def cb(m):
    if joint in m.name:
        k = m.name.index(joint)
        samples.append((m.position[k], m.effort[k] if m.effort else 0.0))
n.create_subscription(JointState, 'joint_states', cb, 50)
cli = n.create_client(SetGains, 'roarm/set_gains')
reg = n.create_client(ServoRegister, 'roarm/servo_register')
if not cli.wait_for_service(timeout_sec=5):
    print('roarm/set_gains not available (driver running with enable_commands:=true?)'); sys.exit(1)
def spin_for(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
def set_gains(p, i):
    f = cli.call_async(SetGains.Request(joint=joint, p=p, i=i))
    rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    return f.result()
def read_reg(addr):
    if not reg.wait_for_service(timeout_sec=2):
        return None
    f = reg.call_async(ServoRegister.Request(joint=joint, addr=addr, value=-1))
    rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    r = f.result()
    return r.values[0] if r and r.success and r.values else None
orig_p, orig_i = read_reg(21), read_reg(23)
if orig_p is None or orig_i is None:
    print('could not read current gains (firmware with T:214 needed); will restore P=16 I=0'); orig_p, orig_i = 16, 0
print(f'current gains P={orig_p} I={orig_i}')
print(f'{joint}, target {target:+.4f} rad')
print(f'{"P":>3} {"I":>3} {"mean err (rad)":>15} {"deg":>7} {"jitter std":>11} {"p-p":>7} {"load":>6}')
try:
    for p, i in settings:
        r = set_gains(p, i)
        if not r or not r.success:
            print(f'{p:3d} {i:3d}  set_gains failed: {r.message if r else "timeout"}'); continue
        spin_for(3.0)                 # settle
        samples.clear(); spin_for(3.0)
        if not samples:
            print(f'{p:3d} {i:3d}  no joint_states'); continue
        pos = [s[0] for s in samples]; load = [s[1] for s in samples]
        err = statistics.mean(pos) - target
        print(f'{p:3d} {i:3d} {err:+15.4f} {err*57.2958:+7.2f} {statistics.pstdev(pos):11.4f} '
              f'{max(pos)-min(pos):7.4f} {statistics.mean(load):6.0f}')
finally:
    set_gains(orig_p, orig_i)
    print(f'restored P={orig_p} I={orig_i}')
    rclpy.shutdown()
