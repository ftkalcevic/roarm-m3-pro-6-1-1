"""ROS 2 driver for a Waveshare RoArm-M3 (stock or modified) over USB serial.

Publishes:
  /joint_states          sensor_msgs/JointState  (positions in URDF convention, effort = raw servo load)
  /roarm/feedback_raw    std_msgs/String         (each firmware feedback line, for debugging)
  /roarm/joint_table     roarm_msgs/JointTable   (one row per joint: name, rad, deg, load, raw firmware value;
                                                  for a Table panel on /roarm/joint_table.joints; table_rate Hz)
Subscribes (only when the enable_commands parameter is true):
  /roarm/joint_command   sensor_msgs/JointState  (target positions by URDF joint name; joints not named hold their position)
Services (only when enable_commands is true):
  /roarm/set_torque      roarm_msgs/SetTorque       (make joints limp / hold, without moving; firmware T:211)
  /roarm/calibrate       roarm_msgs/CalibrateJoint  (store a limp joint's current position as `angle` (default 0); firmware T:213)
  /roarm/set_gains       roarm_msgs/SetGains        (servo P/I gains for a joint, until reboot; firmware T:108)
  /roarm/servo_register  roarm_msgs/ServoRegister   (read/write gain and dead-band registers; firmware T:214)
  Joint commands are refused while any joint is limp.

The joint list comes from a YAML file (the joint_map parameter), so joints can be added without code changes.

Opening the serial port resets the ESP32, and the arm then drives to its power-on pose.
The node opens the port once and keeps it open.
"""
import json
import math
import threading
import time

import serial
import yaml

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from roarm_msgs.msg import JointRow, JointTable
from roarm_msgs.srv import CalibrateJoint, ServoRegister, SetGains, SetTorque


class Joint:
    def __init__(self, d):
        self.name = d['name']
        self.fb = d['fb']
        self.load = d.get('load')
        self.cmd = d.get('cmd')
        self.sign = float(d.get('sign', 1.0))
        self.offset = float(d.get('offset', 0.0))
        self.min = float(d.get('min', -math.pi))
        self.max = float(d.get('max', math.pi))
        self.servos = [int(i) for i in d.get('servos', [])]
        self.fw_joint = d.get('fw_joint')
        self.calib_pose = d.get('calib_pose', '')
        if self.sign == 0.0:
            raise ValueError(f'joint {self.name}: sign must be non-zero')

    def to_urdf(self, fw):
        return self.sign * fw + self.offset

    def to_firmware(self, urdf):
        return (urdf - self.offset) / self.sign


class RoArmDriver(Node):
    def __init__(self):
        super().__init__('roarm_driver')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 921600)  # firmware from 2026-12-11; older firmware: 115200
        self.declare_parameter('joint_map', '')
        self.declare_parameter('enable_commands', False)
        self.declare_parameter('speed', 200)          # servo steps/s (4096 steps/rev). 0 would mean MAX speed: refused.
        self.declare_parameter('acc', 10)             # 1-254, units of 100 steps/s^2. 0 would mean MAX: refused.
        self.declare_parameter('max_command_rate', 10.0)  # Hz; extra commands are dropped
        self.declare_parameter('poll_after', 2.0)     # s without feedback before polling with {"T":105}
        self.declare_parameter('table_rate', 10.0)    # Hz for /roarm/joint_table; 0 disables it

        path = self.get_parameter('joint_map').value
        if not path:
            raise RuntimeError('joint_map parameter (path to a joint YAML) is required')
        with open(path) as f:
            self.joints = [Joint(d) for d in yaml.safe_load(f)['joints']]
        self.by_name = {j.name: j for j in self.joints}

        self.speed = int(self.get_parameter('speed').value)
        self.acc = int(self.get_parameter('acc').value)
        if self.speed <= 0 or not 1 <= self.acc <= 254:
            raise RuntimeError('speed must be > 0 and acc 1-254 (0 means full speed on this firmware)')
        self.min_cmd_period = 1.0 / float(self.get_parameter('max_command_rate').value)
        self.poll_after = float(self.get_parameter('poll_after').value)

        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.raw_pub = self.create_publisher(String, 'roarm/feedback_raw', 10)
        table_rate = float(self.get_parameter('table_rate').value)
        self.table_pub = self.create_publisher(JointTable, 'roarm/joint_table', 10) if table_rate > 0 else None
        self.table_period = 1.0 / table_rate if table_rate > 0 else 0.0
        self.last_table_time = 0.0

        self.enable_commands = bool(self.get_parameter('enable_commands').value)
        if self.enable_commands:
            self.create_subscription(JointState, 'roarm/joint_command', self.on_command, 10)
            self.create_service(SetTorque, 'roarm/set_torque', self.on_set_torque)
            self.create_service(CalibrateJoint, 'roarm/calibrate', self.on_calibrate)
            self.create_service(SetGains, 'roarm/set_gains', self.on_set_gains)
            self.create_service(ServoRegister, 'roarm/servo_register', self.on_servo_register)
            no_cmd = [j.name for j in self.joints if not j.cmd]
            if no_cmd:
                self.get_logger().warn(f'these joints have no command key and cannot be moved: {no_cmd}')
        else:
            self.get_logger().info('read-only: enable_commands is false')

        self.last_fw = {}          # latest firmware feedback dict
        # Last commanded firmware angle per command key. Joints a command doesn't name are held here,
        # NOT at their measured position: loaded joints sag, and re-sending the sagged position
        # makes the arm creep with every command.
        self.targets = {}
        self.limp = set()          # joint names whose torque is off
        self.calib_result = None   # last {"T":213,...} reply from the firmware
        self.reg_result = None     # last {"T":214,...} reply
        self.last_fb_time = 0.0
        self.last_cmd_time = 0.0
        self.write_lock = threading.Lock()

        port = self.get_parameter('port').value
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = int(self.get_parameter('baud').value)
        self.ser.timeout = 0.1
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.get_logger().info(f'opened {port}; the ESP32 may reset and move the arm to its power-on pose')

        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.create_timer(0.5, self.poll_if_quiet)

    # ---- serial ----
    def write(self, obj):
        line = json.dumps(obj, separators=(',', ':')) + '\n'
        with self.write_lock:
            self.ser.write(line.encode())

    def read_loop(self):
        while self.running and rclpy.ok():
            try:
                raw = self.ser.readline()
            except serial.SerialException as e:
                self.get_logger().error(f'serial read failed: {e}')
                time.sleep(1.0)
                continue
            if not raw:
                continue
            line = raw.decode('utf-8', errors='replace').strip()
            if not line.startswith('{'):
                self.get_logger().info(f'firmware: {line}')
                if 'rst:' in line or 'Server Starts' in line:
                    if self.targets or self.limp:
                        self.get_logger().warn('ESP32 rebooted; forgetting held targets and limp joints')
                    self.targets = {}
                    self.limp = set()
                continue
            try:
                d = json.loads(line)
            except json.JSONDecodeError:
                continue
            if d.get('T') == 1051:
                self.on_feedback(d, line)
            elif d.get('T') == 213:
                self.calib_result = d
                self.get_logger().info(f'firmware: {line}')
            elif d.get('T') == 214:
                self.reg_result = d
                self.get_logger().info(f'firmware: {line}')
            else:
                self.get_logger().info(f'firmware: {line}')

    def poll_if_quiet(self):
        # Stock firmware only answers requests; the modified one streams on its own.
        if time.monotonic() - self.last_fb_time > self.poll_after:
            self.write({'T': 105})

    # ---- feedback ----
    def on_feedback(self, d, line):
        self.last_fw = d
        self.last_fb_time = time.monotonic()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for j in self.joints:
            if j.fb not in d:
                continue
            msg.name.append(j.name)
            msg.position.append(j.to_urdf(float(d[j.fb])))
            msg.effort.append(float(d.get(j.load, 0.0)) if j.load else 0.0)
        self.js_pub.publish(msg)
        self.raw_pub.publish(String(data=line))
        if self.table_pub and self.last_fb_time - self.last_table_time >= self.table_period:
            self.last_table_time = self.last_fb_time
            self.publish_table(d, msg)

    def publish_table(self, d, js):
        table = JointTable()
        table.header = js.header
        for j in self.joints:
            if j.fb not in d:
                continue
            fw = float(d[j.fb])
            urdf = j.to_urdf(fw)
            table.joints.append(JointRow(
                name=j.name, rad=round(urdf, 4), deg=round(math.degrees(urdf), 2),
                load=float(d.get(j.load, 0.0)) if j.load else 0.0, firmware=round(fw, 4)))
        self.table_pub.publish(table)

    # ---- commands ----
    def on_command(self, msg):
        now = time.monotonic()
        if now - self.last_cmd_time < self.min_cmd_period:
            return
        if not self.last_fw or now - self.last_fb_time > 1.0:
            self.get_logger().warn('no recent feedback; ignoring command')
            return
        if self.limp:
            self.get_logger().warn(f'joints are limp {sorted(self.limp)}; turn torque on before commanding')
            return
        targets = dict(zip(msg.name, msg.position))
        unknown = [n for n in targets if n not in self.by_name]
        if unknown:
            self.get_logger().warn(f'ignoring unknown joints {unknown}')
        cmd = {'T': 102}
        for j in self.joints:
            if not j.cmd:
                if j.name in targets:
                    self.get_logger().warn(f'{j.name} has no command key; not moved')
                continue
            if j.name in targets:
                urdf = targets[j.name]
                clamped = min(max(urdf, j.min), j.max)
                if clamped != urdf:
                    self.get_logger().warn(f'{j.name}: {urdf:.3f} clamped to {clamped:.3f}')
                fw = j.to_firmware(clamped)
            elif j.cmd in self.targets:
                fw = self.targets[j.cmd]        # hold at the last commanded target
            elif j.fb in self.last_fw:
                fw = float(self.last_fw[j.fb])  # first command: start from where it is
            else:
                self.get_logger().error(f'no feedback for {j.name}; refusing command')
                return
            cmd[j.cmd] = round(fw, 4)
        for j in self.joints:
            if j.cmd and j.cmd in cmd:
                self.targets[j.cmd] = cmd[j.cmd]
        cmd['spd'] = self.speed
        cmd['acc'] = self.acc
        self.last_cmd_time = now
        self.get_logger().info(f'send {cmd}')
        self.write(cmd)

    # ---- torque / calibration ----
    def on_set_torque(self, req, resp):
        unknown = [n for n in req.joints if n not in self.by_name]
        no_ids = [n for n in req.joints if n in self.by_name and not self.by_name[n].servos]
        if unknown or no_ids or not req.joints:
            resp.success = False
            resp.message = f'unknown joints {unknown}, joints without servo IDs {no_ids}' if req.joints else 'no joints given'
            return resp
        for n in req.joints:
            j = self.by_name[n]
            for sid in j.servos:
                self.write({'T': 211, 'id': sid, 'cmd': 1 if req.enable else 0})
                time.sleep(0.02)
            if req.enable:
                self.limp.discard(n)
                if j.cmd:
                    self.targets.pop(j.cmd, None)   # next command starts from where it now is
            else:
                self.limp.add(n)
        state = 'holding' if req.enable else 'LIMP (support it)'
        self.get_logger().warn(f'torque {"on" if req.enable else "off"}: {list(req.joints)} now {state}')
        resp.success = True
        resp.message = f'{list(req.joints)} {state}; limp now: {sorted(self.limp)}'
        return resp

    def on_calibrate(self, req, resp):
        j = self.by_name.get(req.joint)
        if j is None or not j.servos:
            resp.success = False
            resp.message = f'unknown joint or no servo IDs: {req.joint}'
            return resp
        if req.joint not in self.limp:
            resp.success = False
            resp.message = f'{req.joint} is not limp; call /roarm/set_torque enable=false first and hold it: {j.calib_pose}'
            return resp
        if j.fw_joint is None:
            resp.success = False
            resp.message = f'{req.joint} has no fw_joint in the joint map'
            return resp
        angle = math.radians(req.angle) if req.degrees else req.angle
        if not j.min - 1e-6 <= angle <= j.max + 1e-6:
            resp.success = False
            resp.message = f'{req.joint}: angle {angle:.4f} rad is outside its limits [{j.min}, {j.max}]'
            return resp
        before = self.last_fw.get(j.fb)
        before_urdf = j.to_urdf(float(before)) if before is not None else None
        fw = j.to_firmware(angle)
        self.calib_result = None
        self.write({'T': 213, 'joint': int(j.fw_joint), 'rad': round(fw, 5)})
        deadline = time.monotonic() + 3.0   # servo EEPROM writes take a moment
        while self.calib_result is None and time.monotonic() < deadline:
            time.sleep(0.05)
        r = self.calib_result
        ok = bool(r) and all(r.get('ok', [])) and len(r.get('ok', [])) == len(j.servos)
        if j.cmd:
            self.targets.pop(j.cmd, None)
        was = f'it read {before_urdf:.4f} rad just before, so the correction is {angle - before_urdf:+.4f} rad. ' \
            if before_urdf is not None else ''
        if not ok:
            resp.success = False
            resp.message = (f'{req.joint}: calibration FAILED or no reply; firmware said {r}. '
                            f'Joint is still limp.')
            self.get_logger().error(resp.message)
            return resp
        msg = (f'{req.joint} calibrated to {angle:.4f} rad (servos {j.servos}, servo pos {r.get("pos")} '
               f'target {r.get("goal")}); {was}Still limp: set torque on to hold it.')
        self.get_logger().warn(msg)
        resp.success = True
        resp.message = msg
        return resp

    def on_set_gains(self, req, resp):
        j = self.by_name.get(req.joint)
        if j is None or j.fw_joint is None:
            resp.success = False
            resp.message = f'unknown joint or no fw_joint: {req.joint}'
            return resp
        if not 1 <= req.p <= 64 or req.i > 32:
            resp.success = False
            resp.message = 'refused: p must be 1-64 and i 0-32'
            return resp
        self.write({'T': 108, 'joint': int(j.fw_joint), 'p': int(req.p), 'i': int(req.i)})
        msg = f'{req.joint}: P={req.p} I={req.i} (servos {j.servos}) until the next reboot'
        self.get_logger().warn(msg)
        resp.success = True
        resp.message = msg
        return resp

    def on_servo_register(self, req, resp):
        j = self.by_name.get(req.joint)
        if j is None or not j.servos:
            resp.success = False
            resp.message = f'unknown joint or no servo IDs: {req.joint}'
            return resp
        if req.addr not in (21, 22, 23, 26, 27):
            resp.success = False
            resp.message = 'addr must be 21 (P), 22 (D), 23 (I), 26 (CW dead band) or 27 (CCW dead band)'
            return resp
        if req.value > 254 or (req.addr in (26, 27) and req.value > 16):
            resp.success = False
            resp.message = 'refused: value too large (dead band max 16 here)'
            return resp
        values = []
        for sid in j.servos:
            self.reg_result = None
            cmd = {'T': 214, 'id': sid, 'addr': int(req.addr)}
            if req.value >= 0:
                cmd['value'] = int(req.value)
            self.write(cmd)
            deadline = time.monotonic() + 1.0
            while self.reg_result is None and time.monotonic() < deadline:
                time.sleep(0.02)
            r = self.reg_result
            if not r or 'value' not in r:
                resp.success = False
                resp.message = f'no reply from servo {sid}: {r}'
                resp.values = values
                return resp
            values.append(int(r['value']))
        resp.success = req.value < 0 or all(v == req.value for v in values)
        resp.values = values
        resp.message = f'{req.joint} servos {j.servos} addr {req.addr}: {values}'
        self.get_logger().warn(('wrote ' if req.value >= 0 else 'read ') + resp.message)
        return resp

    def close(self):
        self.running = False
        self.reader.join(timeout=1.0)
        self.ser.close()


def main(args=None):
    rclpy.init(args=args)
    node = RoArmDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
