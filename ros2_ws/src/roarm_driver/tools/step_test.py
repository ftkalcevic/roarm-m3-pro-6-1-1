#!/usr/bin/env python3
"""Step response of one joint at given servo gains: move by +delta and back, report overshoot/settling.

Needs the driver running with enable_commands:=true.
Usage: step_test.py <joint> <base_rad> <delta_rad> "p,i" ["p,i" ...]
  e.g. step_test.py shoulder_rotate 0.0 0.2 16,0 16,4
Restores the joint's previous P and I at the end.
"""
import sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from roarm_msgs.srv import ServoRegister, SetGains

joint, base, delta = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
settings = [tuple(int(x) for x in a.split(',')) for a in sys.argv[4:]]
rclpy.init(); n = Node('step_test')
trace = []
def cb(m):
    if joint in m.name:
        trace.append((time.monotonic(), m.position[m.name.index(joint)]))
n.create_subscription(JointState, 'joint_states', cb, 50)
pub = n.create_publisher(JointState, 'roarm/joint_command', 10)
cli = n.create_client(SetGains, 'roarm/set_gains')
reg = n.create_client(ServoRegister, 'roarm/servo_register')
if not cli.wait_for_service(timeout_sec=5):
    print('roarm/set_gains not available'); sys.exit(1)
def spin_for(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)
def set_gains(p, i):
    f = cli.call_async(SetGains.Request(joint=joint, p=p, i=i)); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
def command(x):
    pub.publish(JointState(name=[joint], position=[x]))
def analyse(t0, start, goal, seg):
    d = goal - start
    pts = [(t - t0, x) for t, x in seg]
    over = max(((x - goal) * (1 if d > 0 else -1) for _, x in pts), default=0.0)
    settle = next((t for k, (t, x) in enumerate(pts) if all(abs(y - goal) < 0.01 for _, y in pts[k:])), None)
    final = pts[-1][1] - goal if pts else float('nan')
    return over, settle, final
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
spin_for(1.0)
print(f'{joint}: {base:+.3f} -> {base+delta:+.3f} -> {base:+.3f} rad')
print(f'{"P":>3} {"I":>3} {"move":>6} {"overshoot":>10} {"settle<0.01":>12} {"final err":>10}')
try:
    for p, i in settings:
        set_gains(p, i); command(base); spin_for(3.0)
        for start, goal in ((base, base + delta), (base + delta, base)):
            trace.clear(); t0 = time.monotonic(); command(goal); spin_for(4.0)
            over, settle, final = analyse(t0, start, goal, list(trace))
            s = f'{settle:.2f}s' if settle is not None else 'never'
            print(f'{p:3d} {i:3d} {"out" if goal != base else "back":>6} {over:+10.4f} {s:>12} {final:+10.4f}')
finally:
    command(base); spin_for(2.0); set_gains(orig_p, orig_i); print(f'restored P={orig_p} I={orig_i}'); rclpy.shutdown()
