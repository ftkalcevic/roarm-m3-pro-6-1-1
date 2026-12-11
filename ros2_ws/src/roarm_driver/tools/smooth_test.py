#!/usr/bin/env python3
"""Compare a move done as one step command with the same move streamed as a smooth trajectory.

Usage:
  smooth_test.py [--duration 2.0] [--rate 40] [--speed 600] [--acc 50] [--modes step,stream]
                 [--i-values 4,0] [--lead 0.25] joint=target [joint=target ...]

Each joint goes from where it is now to its target (radians, URDF convention), then back.

  step    one /roarm/joint_command with the driver's launch speed/acc: what you get today.
  stream  a minimum-jerk path, all joints starting and stopping together, sent at --rate Hz,
          with the servo speed limit (--speed, steps/s) and acceleration (--acc) set high enough
          for the servos to follow the stream instead of running their own ramps.

--i-values runs every mode once per servo I gain listed, set on all the moving joints
(RAM only; each joint's own P and I are read first and put back at the end).

Records /joint_states and the commands sent throughout and prints, per move and joint: time to reach the target,
overshoot, final error, peak speed, and "roughness" (RMS change in speed between feedback
samples once smoothed: lower is smoother). Writes a CSV and a PNG plot to --out.

The driver must run with enable_commands:=true. The driver's speed, acc and max_command_rate
are restored at the end. Moves the arm: keep clear.
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from roarm_msgs.srv import ServoRegister, SetGains
from sensor_msgs.msg import JointState

STEP_RAD = 2 * math.pi / 4096


def minjerk(s):
    return s * s * s * (10 - 15 * s + 6 * s * s)


def minjerk_peak_speed(dist, T):
    return 1.875 * abs(dist) / T


class Tester(Node):
    def __init__(self):
        super().__init__('smooth_test')
        self.pub = self.create_publisher(JointState, 'roarm/joint_command', 10)
        self.create_subscription(JointState, 'joint_states', self.on_js, 50)
        self.get_cli = self.create_client(GetParameters, 'roarm_driver/get_parameters')
        self.set_cli = self.create_client(SetParameters, 'roarm_driver/set_parameters')
        self.gain_cli = self.create_client(SetGains, 'roarm/set_gains')
        self.reg_cli = self.create_client(ServoRegister, 'roarm/servo_register')
        self.cmds = []         # (t, {name: target})
        self.latest = {}
        self.log = []          # (t, {name: pos}, {name: load})
        self.recording = False
        self.t0 = time.monotonic()

    def on_js(self, m):
        pos = dict(zip(m.name, m.position))
        self.latest = pos
        if self.recording:
            self.log.append((time.monotonic() - self.t0, pos, dict(zip(m.name, m.effort))))

    def spin_for(self, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.002)

    def call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=3):
            sys.exit(f'{cli.srv_name} not available: is the driver running?')
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=5)
        return f.result()

    def get_params(self, names):
        r = self.call(self.get_cli, GetParameters.Request(names=names))
        out = {}
        for n, v in zip(names, r.values):
            out[n] = v.integer_value if v.type == ParameterType.PARAMETER_INTEGER else v.double_value
        return out

    def set_params(self, speed, acc, rate):
        ps = [Parameter(name='speed', value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(speed))),
              Parameter(name='acc', value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(acc))),
              Parameter(name='max_command_rate', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(rate)))]
        r = self.call(self.set_cli, SetParameters.Request(parameters=ps))
        bad = [x.reason for x in r.results if not x.successful]
        if bad:
            sys.exit(f'driver refused parameters: {bad}')

    def read_reg(self, joint, addr):
        r = self.call(self.reg_cli, ServoRegister.Request(joint=joint, addr=addr, value=-1))
        if not (r and r.success and r.values):
            sys.exit(f'could not read register {addr} of {joint}: {r.message if r else "no reply"}')
        return r.values[0]

    def set_gains(self, joint, p, i):
        r = self.call(self.gain_cli, SetGains.Request(joint=joint, p=int(p), i=int(i)))
        if not (r and r.success):
            raise RuntimeError(f'set_gains {joint} {p},{i} failed: {r.message if r else "no reply"}')

    def send(self, targets):
        self.cmds.append((time.monotonic() - self.t0, dict(targets)))
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(targets)
        m.position = [float(v) for v in targets.values()]
        self.pub.publish(m)


def interp_time(ts, xs, x):
    """First time the series ts/xs passes x (linear interpolation), or nan."""
    for i in range(1, len(xs)):
        a, b = xs[i - 1], xs[i]
        if (a - x) * (b - x) <= 0 and a != b:
            return ts[i - 1] + (ts[i] - ts[i - 1]) * (x - a) / (b - a)
    return float('nan')


def analyse(rows, joints, start, goal, t_start, t_end, cmds=()):
    """rows: list of (t, pos) within one move. Returns a dict per joint."""
    out = {}
    for j in joints:
        ts = [t for t, p in rows if j in p]
        xs = [p[j] for t, p in rows if j in p]
        if len(xs) < 5:
            continue
        d = goal[j] - start[j]
        sgn = 1 if d >= 0 else -1
        tol = 3 * STEP_RAD
        reach = next((t - t_start for t, x in zip(ts, xs) if abs(x - goal[j]) <= tol), float('nan'))
        over = max(0.0, max(sgn * (x - goal[j]) for x in xs))
        # speed from a 5-sample centred difference (feedback is quantised to 0.0015 rad steps)
        k = 2
        vs = [(xs[i + k] - xs[i - k]) / (ts[i + k] - ts[i - k]) for i in range(k, len(xs) - k)]
        peak = max((abs(v) for v in vs), default=0.0)
        dv = [vs[i + 1] - vs[i] for i in range(len(vs) - 1)]
        rough = math.sqrt(sum(x * x for x in dv) / len(dv)) if dv else 0.0
        # lag behind the commands: when the command passed a fraction of the move vs when the arm did
        cts = [t for t, c in cmds if j in c]
        cxs = [c[j] for t, c in cmds if j in c]
        lags = {}
        if len(cts) > 2:
            for frac in (0.05, 0.25, 0.5, 0.75):
                x = start[j] + d * frac
                lags[frac] = interp_time(ts, xs, x) - interp_time(cts, cxs, x)
        out[j] = dict(reach=reach, over=over, final=xs[-1] - goal[j], peak=peak, rough=rough, lags=lags)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('targets', nargs='+', help='joint=target_rad')
    ap.add_argument('--duration', type=float, default=2.0, help='stream move time, s')
    ap.add_argument('--rate', type=float, default=40.0, help='stream rate, Hz (firmware takes ~60/s max)')
    ap.add_argument('--speed', type=int, default=600, help='servo speed limit while streaming, steps/s')
    ap.add_argument('--acc', type=int, default=50, help='servo acceleration while streaming, 1-254')
    ap.add_argument('--modes', default='step,stream')
    ap.add_argument('--lead', type=float, default=0.0,
                    help='stream: send the planned position this many seconds ahead (cancels servo lag)')
    ap.add_argument('--i-values', default='', help='servo I gains to try, e.g. 4,0 (default: leave as is)')
    ap.add_argument('--settle', type=float, default=2.5, help='record this long after each move, s')
    ap.add_argument('--out', default='.', help='directory for the CSV and PNG')
    a = ap.parse_args()
    if not 1 <= a.acc <= 254 or a.speed <= 0 or not 0 < a.rate <= 50:
        sys.exit('need --speed > 0, --acc 1-254, 0 < --rate <= 50')

    goal_out = {}
    for t in a.targets:
        n, v = t.split('=')
        goal_out[n] = float(v)
    modes = [m.strip() for m in a.modes.split(',') if m.strip()]

    rclpy.init()
    n = Tester()
    orig = n.get_params(['speed', 'acc', 'max_command_rate'])
    print(f"driver now: speed {orig['speed']}, acc {orig['acc']}, max_command_rate {orig['max_command_rate']:g}")
    n.spin_for(1.0)
    missing = [j for j in goal_out if j not in n.latest]
    if missing:
        sys.exit(f'no feedback for {missing}')
    home = {j: n.latest[j] for j in goal_out}
    for j in goal_out:
        top = minjerk_peak_speed(goal_out[j] - home[j], a.duration) / STEP_RAD
        print(f'{j}: {home[j]:+.4f} -> {goal_out[j]:+.4f} rad; stream peak {top:.0f} steps/s')
        if 'stream' in modes and top > a.speed:
            sys.exit(f'{j}: stream needs {top:.0f} steps/s but --speed is {a.speed}; raise --speed or --duration')

    i_values = [int(x) for x in a.i_values.split(',') if x.strip()] or [None]
    if any(i is not None and not 0 <= i <= 32 for i in i_values):
        sys.exit('--i-values must be 0-32')
    orig_gains = {}
    if i_values != [None]:
        for j in goal_out:
            orig_gains[j] = (n.read_reg(j, 21), n.read_reg(j, 23))
        print('servo gains now:', ', '.join(f'{j} P={p} I={i}' for j, (p, i) in orig_gains.items()))

    results = []
    n.recording = True
    try:
      for ival in i_values:
        if ival is not None:
            for j, (p, _) in orig_gains.items():
                n.set_gains(j, p, ival)
            n.spin_for(1.5)
        for mode in modes:
              for leg, (start, goal) in enumerate(((home, goal_out), (goal_out, home))):
                  label = f"{mode} {'out' if leg == 0 else 'back'}" + (f' I={ival}' if ival is not None else '')
                  if mode == 'step':
                      n.set_params(orig['speed'], orig['acc'], orig['max_command_rate'])
                      n.spin_for(0.3)
                      t_start = time.monotonic() - n.t0
                      n.send(goal)
                      n.spin_for(0.05)
                  else:
                      n.set_params(a.speed, a.acc, min(50.0, a.rate * 1.25))
                      n.spin_for(0.3)
                      t_start = time.monotonic() - n.t0
                      period = 1.0 / a.rate
                      k = 0
                      while True:
                          s = min(1.0, (k * period + a.lead) / a.duration)
                          n.send({j: start[j] + (goal[j] - start[j]) * minjerk(s) for j in goal})
                          if s >= 1.0:
                              break
                          k += 1
                          nxt = t_start + k * period
                          while time.monotonic() - n.t0 < nxt:
                              rclpy.spin_once(n, timeout_sec=0.001)
                  # wait for the move plus settle time
                  n.spin_for(a.duration + a.settle)
                  t_end = time.monotonic() - n.t0
                  rows = [(t, p) for t, p, _ in n.log if t_start <= t <= t_end]
                  cm = [(t, c) for t, c in n.cmds if t_start - 0.01 <= t <= t_end]
                  results.append((label, t_start, analyse(rows, list(goal), start, goal, t_start, t_end, cm)))
                  print(label, 'done')
    finally:
        for j, (p, i) in orig_gains.items():
            n.set_gains(j, p, i)
        if orig_gains:
            print('restored gains:', ', '.join(f'{j} P={p} I={i}' for j, (p, i) in orig_gains.items()))
        n.set_params(orig['speed'], orig['acc'], orig['max_command_rate'])
        print(f"restored speed {orig['speed']}, acc {orig['acc']}, max_command_rate {orig['max_command_rate']:g}")

    print(f"\n{'move':<18} {'joint':<16} {'reach(s)':>8} {'overshoot':>9} {'final':>8} {'peak rad/s':>10} {'rough':>7}   lag behind command at 5/25/50/75% of move (s)")
    for label, _, res in results:
        for j, r in res.items():
            lg = '  '.join(f'{v:5.2f}' for v in r['lags'].values()) if r['lags'] else '-'
            print(f"{label:<18} {j:<16} {r['reach']:8.2f} {r['over']:9.4f} {r['final']:+8.4f} {r['peak']:10.3f} {r['rough']:7.4f}   {lg}")

    os.makedirs(a.out, exist_ok=True)
    stamp = time.strftime('%Y%m%d-%H%M%S')
    csv_path = os.path.join(a.out, f'smooth_test_{stamp}.csv')
    joints = list(goal_out)
    with open(csv_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t'] + joints + [f'load_{j}' for j in joints])
        for t, p, l in n.log:
            w.writerow([f'{t:.4f}'] + [f'{p.get(j, float("nan")):.5f}' for j in joints] + [l.get(j, '') for j in joints])
    print(f'\nCSV: {os.path.abspath(csv_path)}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(len(results), 2, figsize=(12, 2.6 * len(results)), squeeze=False)
        for row, (label, t_start, res) in enumerate(results):
            t_end = results[row + 1][1] if row + 1 < len(results) else n.log[-1][0]
            seg = [(t - t_start, p) for t, p, _ in n.log if t_start - 0.2 <= t <= t_end]
            for j in joints:
                ts = [t for t, p in seg if j in p]
                xs = [p[j] for t, p in seg if j in p]
                line, = axes[row][0].plot(ts, xs, label=j)
                cseg = [(t - t_start, c[j]) for t, c in n.cmds if t_start - 0.01 <= t <= t_end and j in c]
                if len(cseg) > 1:
                    axes[row][0].plot([t for t, _ in cseg], [x for _, x in cseg], '--', color=line.get_color(), lw=1)
                vs = [(xs[i + 2] - xs[i - 2]) / (ts[i + 2] - ts[i - 2]) for i in range(2, len(xs) - 2)]
                axes[row][1].plot(ts[2:-2], vs, label=j)
            axes[row][0].set_ylabel(f'{label}\nrad')
            axes[row][1].set_ylabel('rad/s')
        axes[0][0].set_title('position')
        axes[0][1].set_title('speed')
        axes[0][0].legend(fontsize=8)
        axes[-1][0].set_xlabel('s from command')
        axes[-1][1].set_xlabel('s from command')
        fig.tight_layout()
        png = os.path.join(a.out, f'smooth_test_{stamp}.png')
        fig.savefig(png, dpi=90)
        print(f'PNG: {os.path.abspath(png)}')
    except ImportError:
        print('(matplotlib not installed: no plot)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
