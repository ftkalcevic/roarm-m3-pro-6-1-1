"""ROS 2 driver for a Waveshare RoArm-M3 (stock or modified) over USB serial.

Publishes:
  /joint_states          sensor_msgs/JointState  (positions in URDF convention, effort = raw servo load)
  /roarm/feedback_raw    std_msgs/String         (each firmware feedback line, for debugging)
  /roarm/joint_table     roarm_msgs/JointTable   (one row per joint: name, rad, deg, load, raw firmware value;
                                                  for a Table panel on /roarm/joint_table.joints; table_rate Hz)
Subscribes (only when the enable_commands parameter is true):
  /roarm/joint_command   sensor_msgs/JointState  (target positions by URDF joint name; joints not named hold their position)
  /roarm/jog             sensor_msgs/JointState  (speeds in rad/s in `velocity`, by joint name, for joysticks: streamed
      like move_to, speed changes limited to jog_accel, capped at each joint's max_speed, stopped at joint limits.
      Send it continuously (e.g. 30 Hz): after jog_timeout without one the speeds count as 0 and the arm brakes.
      Each message replaces the last: joints it doesn't name are asked for 0. Anything else that moves the arm
      takes over.)
Services (only when enable_commands is true):
  /roarm/set_torque      roarm_msgs/SetTorque       (make joints limp / hold, without moving; firmware T:211)
  /roarm/calibrate       roarm_msgs/CalibrateJoint  (store a limp joint's current position as `angle` (default 0); firmware T:213)
  /roarm/set_gains       roarm_msgs/SetGains        (servo P/I gains for a joint, until reboot; firmware T:108)
  /roarm/servo_register  roarm_msgs/ServoRegister   (read/write gain and dead-band registers; firmware T:214)
  /roarm/move_to         roarm_msgs/MoveTo          (smooth coordinated move: streamed minimum-jerk path, then
                                                     up to max_corrections short moves to take out sag)
  /roarm/home_gripper    std_srvs/Trigger           (stall homing of the gripper; see below)
  Joint commands are refused while any joint is limp.

Gripper homing: the tool on the quick release (the end_effector parameter, an entry under end_effectors in the joint
map) says how its gripper is homed. The gripper closes at a low torque limit until it stalls; that position becomes
URDF 0 (closed) for this run of the driver, the torque limit goes back to run_torque and the gripper opens to the
tool's open position. It runs once the arm's feedback arrives (on_start) and on /roarm/home_gripper. Until it has
succeeded, gripper commands are refused. The firmware leaves the gripper where it is at power-on.
Actions (with enable_commands):
  /arm_controller/follow_joint_trajectory  control_msgs/FollowJointTrajectory  (for MoveIt etc.: the trajectory is
      splined through its waypoints and streamed like move_to, with the same sag tracking and corrections;
      a new trajectory replaces a running one; cancel stops at the last streamed point)
  /gripper_controller/gripper_cmd          control_msgs/GripperCommand  (gripper opening in rad; max_effort = servo
      torque limit 1-1000; stopping short on an object is reported as stalled and counts as success)
Also publishes (with enable_commands):
  /roarm/move_state      std_msgs/String            (JSON: state moving/correcting/done/stopped, joint errors)

Servo gains: with enable_commands the driver sets the servo_i_joints (base, shoulder, elbow) to P=servo_p (default 32)
and I=servo_i (default 0) at start and after every ESP32 reboot. P=32 halves sag and the friction band. The servos' own integral term removes sag but makes the
joint hop for seconds after every move; move_to corrects sag itself instead. servo_i:=-1 leaves the
firmware's boot gains (P=16, I=4 on base, shoulder and elbow) alone.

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
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from roarm_msgs.msg import JointRow, JointTable
from roarm_msgs.srv import CalibrateJoint, MoveTo, ServoRegister, SetGains, SetTorque

from .motion import MinJerkPlan, SplinePlan, minjerk

STEP_RAD = 2 * math.pi / 4096     # one servo step
MAX_SPEED_CEILING = 4.0           # rad/s; the arm is rated 40 rpm (4.2 rad/s) with no load
# The firmware clamps gripper targets to servo steps 700-3396 (RoArmM3_handJointCtrlRad): in firmware radians,
FW_HAND_MIN = 700 * STEP_RAD
FW_HAND_MAX = 3396 * STEP_RAD


class GripperHoming:
    """A tool's stall-homing settings (the home entry of an end_effectors tool in the joint map)."""
    def __init__(self, tool, d):
        self.torque = int(d.get('torque', 150))
        self.speed = float(d.get('speed', 0.3))
        self.stall_time = float(d.get('stall_time', 0.4))
        self.stall_steps = int(d.get('stall_steps', 3))
        self.open = None if d.get('open') is None else float(d['open'])
        self.run_torque = int(d.get('run_torque', 300))
        self.on_start = bool(d.get('on_start', True))
        if not 50 <= self.torque <= 1000 or not 50 <= self.run_torque <= 1000:
            raise ValueError(f'end_effectors.{tool}.home: torque and run_torque must be 50-1000')
        if not 0.0 < self.speed <= 1.0:
            raise ValueError(f'end_effectors.{tool}.home: speed must be over 0 and at most 1 rad/s')
        if not 0.1 <= self.stall_time <= 2.0 or not 1 <= self.stall_steps <= 50:
            raise ValueError(f'end_effectors.{tool}.home: stall_time must be 0.1-2 s and stall_steps 1-50')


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
        self.correct = bool(d.get('correct', True))   # move_to corrects sag on this joint (not the gripper)
        # In-motion sag tracking (track_gain) on this joint. Off where there is little sag and moves are fast: the
        # servo's normal lag then looks like sag, and the correction makes it overshoot.
        self.track = self.correct and bool(d.get('track', True))
        # Firmware angle the servo is sent to at power-on. Until the driver has commanded a joint, it assumes
        # the servo is still aiming there (if the joint is near it), rather than at its sagged measured position.
        self.init = d.get('init')
        # Fastest peak speed move_to may use on this joint, rad/s; None = the driver's max_joint_speed
        self.max_speed = None if d.get('max_speed') is None else float(d['max_speed'])
        if self.max_speed is not None and not 0.0 < self.max_speed <= MAX_SPEED_CEILING:
            raise ValueError(f'joint {self.name}: max_speed must be over 0 and at most {MAX_SPEED_CEILING} rad/s')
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
        # move_to
        self.declare_parameter('stream_rate', 40.0)       # Hz; the firmware takes up to ~60 commands/s
        self.declare_parameter('stream_command', 215)     # 215: latest-wins streaming (firmware from 2026-12-11); 102: older
        self.declare_parameter('stream_speed', 600)       # servo speed limit while streaming, steps/s (above the plan)
        self.declare_parameter('stream_acc', 50)          # servo acceleration while streaming, 1-254 (x100 steps/s^2). Settable while running
        self.declare_parameter('max_joint_speed', 0.5)    # rad/s peak: move_to with duration 0, corrections, gripper action, joints without max_speed
        self.declare_parameter('min_duration', 0.4)       # s, shortest move or correction
        self.declare_parameter('settle_time', 0.3)        # s after a move before measuring the error
        self.declare_parameter('max_corrections', 2)
        self.declare_parameter('correction_boost', [1.0])  # gain on a joint's error after 0, 1, 2+ passes it did not move; boosting overshot on the arm (2026-12-11)
        self.declare_parameter('track_gain', 6.0)         # 1/s; in-motion sag correction (0 = off). Settable while running. 6 tested 2026-12-11
        self.declare_parameter('track_delay', 0.05)       # s; compare the arm with the plan this long ago (feedback delay)
        self.declare_parameter('track_fade_speed', 0.05)  # rad/s; tracking fades out below this planned joint speed
        self.declare_parameter('stop_time', 0.3)          # s; a cancelled or replaced move brakes smoothly over this
        # jog (/roarm/jog)
        self.declare_parameter('jog_timeout', 0.2)        # s without a jog message before the jog speeds count as 0
        self.declare_parameter('jog_accel', 2.0)          # rad/s^2; how fast jog speeds change (start, stop, reverse)
        self.declare_parameter('init_tolerance', 0.07)
        self.declare_parameter('trajectory_action', 'arm_controller/follow_joint_trajectory')
        self.declare_parameter('trajectory_start_tolerance', 0.1)   # rad; a t=0 point must be this near the arm
        self.declare_parameter('trajectory_goal_tolerance', 0.02)   # rad; default when the goal doesn't give one
        self.declare_parameter('gripper_action', 'gripper_controller/gripper_cmd')
        self.declare_parameter('gripper_joint', 'gripper')
        self.declare_parameter('gripper_tolerance', 0.05)   # rad; closer than this counts as reached    # rad; how near its power-on angle a joint must be to assume it
        self.declare_parameter('correct_tolerance', 4 * STEP_RAD)     # rad (0.35 deg, about the friction band at P=32); smaller errors are left alone
        self.declare_parameter('max_correction', 0.15)    # rad; total correction allowed per joint
        self.declare_parameter('servo_i', 0)              # servo I gain for servo_i_joints; -1 = leave alone
        self.declare_parameter('servo_p', 32)             # firmware boots at 16; 32 halves sag and the friction band (tested 2026-12-11)
        self.declare_parameter('servo_i_joints', ['base_rotate', 'shoulder_rotate', 'elbow_rotate'])

        self.declare_parameter('end_effector', '')        # tool on the quick release: an entry of end_effectors in the joint map

        path = self.get_parameter('joint_map').value
        if not path:
            raise RuntimeError('joint_map parameter (path to a joint YAML) is required')
        with open(path) as f:
            jmap = yaml.safe_load(f)
        joint_dicts = [dict(d) for d in jmap['joints']]
        # The tool's gripper settings replace the gripper joint's, and say how it is homed.
        tools = jmap.get('end_effectors') or {}
        tool = self.get_parameter('end_effector').value
        grip_name = self.get_parameter('gripper_joint').value
        self.home_cfg = None
        if tool:
            if tool not in tools:
                raise RuntimeError(f'end_effector {tool!r} is not in {path} (end_effectors: {sorted(tools)})')
            for d in joint_dicts:
                if d['name'] == grip_name:
                    d.update(tools[tool].get('gripper') or {})
            if tools[tool].get('home'):
                self.home_cfg = GripperHoming(tool, tools[tool]['home'])
        elif tools:
            self.get_logger().warn(f'no end_effector given; gripper settings from the joint list, no homing '
                                   f'(tools in the joint map: {sorted(tools)})')
        self.tool = tool
        self.joints = [Joint(d) for d in joint_dicts]
        self.by_name = {j.name: j for j in self.joints}
        if self.home_cfg and grip_name not in self.by_name:
            raise RuntimeError(f'gripper homing needs the gripper joint {grip_name!r} in the joint map')
        grip = self.by_name.get(grip_name)
        self.grip_max_cfg = grip.max if grip else None      # j.max may be lowered after homing (firmware clamp)
        self.gripper_homed = self.home_cfg is None          # tools without homing use the joint map's offset
        self.home_pending = False                           # start homing when the arm is ready
        self.homing = False
        self.home_lock = threading.Lock()

        self.speed = int(self.get_parameter('speed').value)
        self.acc = int(self.get_parameter('acc').value)
        if self.speed <= 0 or not 1 <= self.acc <= 254:
            raise RuntimeError('speed must be > 0 and acc 1-254 (0 means full speed on this firmware)')
        self.min_cmd_period = 1.0 / float(self.get_parameter('max_command_rate').value)
        self.poll_after = float(self.get_parameter('poll_after').value)
        self.add_on_set_parameters_callback(self.on_set_params)

        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.raw_pub = self.create_publisher(String, 'roarm/feedback_raw', 10)
        table_rate = float(self.get_parameter('table_rate').value)
        self.table_pub = self.create_publisher(JointTable, 'roarm/joint_table', 10) if table_rate > 0 else None
        self.table_period = 1.0 / table_rate if table_rate > 0 else 0.0
        self.last_table_time = 0.0

        self.enable_commands = bool(self.get_parameter('enable_commands').value)
        if self.enable_commands:
            self.create_subscription(JointState, 'roarm/joint_command', self.on_command, 10)
            self.create_subscription(JointState, 'roarm/jog', self.on_jog, 10)
            self.create_service(SetTorque, 'roarm/set_torque', self.on_set_torque)
            self.create_service(CalibrateJoint, 'roarm/calibrate', self.on_calibrate)
            self.create_service(SetGains, 'roarm/set_gains', self.on_set_gains)
            self.create_service(ServoRegister, 'roarm/servo_register', self.on_servo_register)
            self.create_service(MoveTo, 'roarm/move_to', self.on_move_to)
            self.move_pub = self.create_publisher(String, 'roarm/move_state', 10)
            self.traj_server = ActionServer(
                self, FollowJointTrajectory, self.get_parameter('trajectory_action').value,
                execute_callback=self.on_traj_execute, goal_callback=self.on_traj_goal,
                cancel_callback=self.on_traj_cancel, handle_accepted_callback=self.on_traj_accepted,
                callback_group=ReentrantCallbackGroup())
            if self.home_cfg:
                self.create_service(Trigger, 'roarm/home_gripper', self.on_home_gripper,
                                    callback_group=ReentrantCallbackGroup())
                self.home_pending = self.home_cfg.on_start
            if self.get_parameter('gripper_joint').value in self.by_name:
                self.grip_server = ActionServer(
                    self, GripperCommand, self.get_parameter('gripper_action').value,
                    execute_callback=self.on_grip_execute, goal_callback=lambda g: GoalResponse.ACCEPT,
                    cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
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
        self.move_gen = 0          # bumped to stop a move in progress
        self.motion_active = False
        self.traj_lock = threading.Lock()
        self.stop_soft = True          # how the current stop request wants the arm stopped
        self.hard_stops = 0            # bumped by stops that must not brake (joint_command, torque, reboot)
        self.stream_idle = threading.Event()
        self.stream_idle.set()
        self.traj_goal = None
        self.traj_replaced = None
        gp = self.get_parameter
        self.stream_rate = float(gp('stream_rate').value)
        self.stream_t = int(gp('stream_command').value)
        if self.stream_t not in (102, 215):
            raise RuntimeError('stream_command must be 215 or 102')
        self.stream_stats = None   # last {"T":216,...} reply
        self.stream_speed = int(gp('stream_speed').value)
        self.stream_acc = int(gp('stream_acc').value)
        self.max_joint_speed = float(gp('max_joint_speed').value)
        self.min_duration = float(gp('min_duration').value)
        self.settle_time = float(gp('settle_time').value)
        self.max_corrections = int(gp('max_corrections').value)
        self.correct_tol = float(gp('correct_tolerance').value)
        self.max_correction = float(gp('max_correction').value)
        self.boost = [float(x) for x in gp('correction_boost').value] or [1.0]
        self.init_tol = float(gp('init_tolerance').value)
        self.traj_start_tol = float(gp('trajectory_start_tolerance').value)
        self.traj_goal_tol = float(gp('trajectory_goal_tolerance').value)
        self.gripper_joint = gp('gripper_joint').value
        self.gripper_tol = float(gp('gripper_tolerance').value)
        self.gripper_torque = None     # last torque limit sent with T:107 (firmware boots at 300)
        self.track_gain = float(gp('track_gain').value)
        self.track_delay = float(gp('track_delay').value)
        self.track_fade = float(gp('track_fade_speed').value)
        self.stop_time = float(gp('stop_time').value)
        self.jog_timeout = float(gp('jog_timeout').value)
        self.jog_accel = float(gp('jog_accel').value)
        if not 0.05 <= self.jog_timeout <= 2.0 or not 0.1 <= self.jog_accel <= 20.0:
            raise RuntimeError('need jog_timeout 0.05-2 s and jog_accel 0.1-20 rad/s^2')
        self.jog_lock = threading.Lock()
        self.jog_want = {}            # joint name -> asked speed, rad/s (latest /roarm/jog)
        self.jog_time = 0.0           # when it arrived
        self.jog_running = False

        # Per joint: commanded minus intended position left by the last move_to (its sag correction). The next
        # move starts from there and plans in intended positions. Cleared by anything else that commands.
        self.move_offset = {}
        self.servo_i = int(gp('servo_i').value)
        self.servo_p = int(gp('servo_p').value)
        self.servo_i_joints = list(gp('servo_i_joints').value)
        if not 0 < self.stream_rate <= 50 or self.stream_speed <= 0 or not 1 <= self.stream_acc <= 254:
            raise RuntimeError('need 0 < stream_rate <= 50, stream_speed > 0, stream_acc 1-254')
        if self.servo_i > 32 or not 1 <= self.servo_p <= 64:
            raise RuntimeError('servo_i must be -1..32 and servo_p 1-64')
        self.gains_pending = self.enable_commands and self.servo_i >= 0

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
                    self.stop_move('ESP32 rebooted', soft=False)
                    self.move_offset = {}
                    self.gains_pending = self.enable_commands and self.servo_i >= 0
                    self.gripper_torque = None     # the firmware boots with 300
                    if self.homing:
                        self.home_pending = True   # interrupted: start again when the arm is back
                    # A finished homing stays valid: the servo keeps its position, and the firmware leaves the
                    # gripper where it is when it boots.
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
            elif d.get('T') == 216:
                self.stream_stats = d
            elif d.get('T') == 214:
                self.reg_result = d
                self.get_logger().info(f'firmware: {line}')
            else:
                self.get_logger().info(f'firmware: {line}')

    def poll_if_quiet(self):
        # Stock firmware only answers requests; the modified one streams on its own.
        if time.monotonic() - self.last_fb_time > self.poll_after:
            self.write({'T': 105})
        elif self.gains_pending:
            self.apply_servo_gains()
        elif self.home_pending and not self.homing and not self.motion_active and self.ready_to_move() is None:
            self.home_pending = False
            threading.Thread(target=self.home_gripper, args=('driver start',), daemon=True).start()

    def apply_servo_gains(self):
        self.gains_pending = False
        for n in self.servo_i_joints:
            j = self.by_name.get(n)
            if j is None or j.fw_joint is None:
                self.get_logger().warn(f'servo_i_joints: {n} unknown or has no fw_joint')
                continue
            self.write({'T': 108, 'joint': int(j.fw_joint), 'p': self.servo_p, 'i': self.servo_i})
            time.sleep(0.02)
        self.get_logger().info(f'servo gains P={self.servo_p} I={self.servo_i} on {self.servo_i_joints} '
                               '(move_to corrects sag; servo_i:=-1 keeps the firmware gains)')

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
    def on_set_params(self, params):
        """speed, acc and max_command_rate can be changed while running (same checks as at start)."""
        from rcl_interfaces.msg import SetParametersResult
        new = {p.name: p.value for p in params}
        speed = int(new.get('speed', self.speed))
        acc = int(new.get('acc', self.acc))
        rate = float(new.get('max_command_rate', 1.0 / self.min_cmd_period))
        if speed <= 0 or not 1 <= acc <= 254 or not 0 < rate <= 50:
            return SetParametersResult(successful=False,
                                       reason='need speed > 0, acc 1-254, 0 < max_command_rate <= 50')
        tg = float(new.get('track_gain', self.track_gain))
        if not 0.0 <= tg <= 20.0:
            return SetParametersResult(successful=False, reason='track_gain must be 0-20 (1/s)')
        sacc = int(new.get('stream_acc', self.stream_acc))
        if not 1 <= sacc <= 254:
            return SetParametersResult(successful=False, reason='stream_acc must be 1-254')
        if 'stream_acc' in new:
            self.stream_acc = sacc
            self.get_logger().info(f'stream_acc {sacc} ({sacc * 100 * STEP_RAD:.1f} rad/s^2)')
        if any(k in new for k in ('speed', 'acc', 'max_command_rate')):
            self.speed, self.acc, self.min_cmd_period = speed, acc, 1.0 / rate
            self.get_logger().info(f'speed {speed}, acc {acc}, max_command_rate {rate:g} Hz')
        if 'track_gain' in new:
            self.track_gain = tg
            self.get_logger().info(f'track_gain {tg:g} /s')
        return SetParametersResult(successful=True)

    def on_command(self, msg):
        now = time.monotonic()
        if now - self.last_cmd_time < self.min_cmd_period:
            return
        self.stop_move('joint_command received', soft=False)
        self.stream_idle.wait(timeout=0.2)    # don't let a last streamed command land after this one
        self.move_offset = {}
        cmd = self.build_command(dict(zip(msg.name, msg.position)))
        if cmd is None:
            return
        cmd['spd'] = self.speed
        cmd['acc'] = self.acc
        self.last_cmd_time = now
        self.get_logger().debug(f'send {cmd}')
        self.write(cmd)

    def build_command(self, targets, quiet=False):
        """T:102 for URDF-convention targets by joint name; other joints hold their last commanded target.
        Updates self.targets. Returns None (and logs why) if it is not safe to command now."""
        now = time.monotonic()
        if not self.last_fw or now - self.last_fb_time > 1.0:
            self.get_logger().warn('no recent feedback; ignoring command')
            return None
        if self.limp:
            self.get_logger().warn(f'joints are limp {sorted(self.limp)}; turn torque on before commanding')
            return None
        if self.gripper_joint in targets and not self.gripper_homed:
            self.get_logger().warn(f'command names the gripper: {self.unhomed_why()}')
            return None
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
                if clamped != urdf and not quiet:
                    self.get_logger().warn(f'{j.name}: {urdf:.3f} clamped to {clamped:.3f}')
                fw = j.to_firmware(clamped)
            elif j.cmd in self.targets:
                fw = self.targets[j.cmd]        # hold at the last commanded target
            elif j.fb in self.last_fw:
                fw = self.assumed_goal(j)       # first command: where the servo is probably aiming
            else:
                self.get_logger().error(f'no feedback for {j.name}; refusing command')
                return None
            cmd[j.cmd] = round(fw, 4)
        for j in self.joints:
            if j.cmd and j.cmd in cmd:
                self.targets[j.cmd] = cmd[j.cmd]
        return cmd

    def assumed_goal(self, j):
        """Firmware angle a joint's servo is probably aiming at when the driver has not commanded it: its
        power-on angle if it is near it (a sagged joint sits a little off its goal, and commanding the measured
        position would add the sag again), else where it is."""
        fw = float(self.last_fw[j.fb])
        if j.init is not None and abs(fw - float(j.init)) <= self.init_tol:
            return float(j.init)
        return fw

    # ---- streamed motion: move_to and FollowJointTrajectory share this ----
    def commanded(self, j):
        """Joint's last commanded position (URDF), or where its servo is probably aiming."""
        if j.cmd in self.targets:
            return j.to_urdf(self.targets[j.cmd])
        return j.to_urdf(self.assumed_goal(j))

    def measured(self, j):
        return j.to_urdf(float(self.last_fw[j.fb]))

    def servo_speed_limit(self):
        """Fastest joint speed a plan may ask for, rad/s: under the servo speed limit used while streaming."""
        return 0.85 * self.stream_speed * STEP_RAD

    def stream_cap(self, peak):
        """Servo speed limit (steps/s) to send with a stream whose fastest joint peaks at peak rad/s."""
        return max(self.stream_speed, math.ceil(peak / (0.85 * STEP_RAD)))

    def move_duration(self, dists, asked):
        """Duration for a move_to ({joint: distance}) and the joint that made it longer than asked, or None.
        asked 0: the gentle max_joint_speed. Otherwise as asked, unless that takes a joint over its max_speed."""
        gentle = min(self.max_joint_speed, self.servo_speed_limit())
        need, slowest = self.min_duration, None
        for n, d in dists.items():
            lim = self.by_name[n].max_speed or gentle
            if asked <= 0:
                lim = min(lim, gentle)
            if 1.875 * abs(d) / lim > need:
                need, slowest = 1.875 * abs(d) / lim, n
        return max(asked, need), (slowest if 0 < asked < need - 1e-3 else None)

    def plan_duration(self, dists):
        """Duration so no joint's minimum-jerk peak speed (1.875 d/T) exceeds max_joint_speed or what the
        servo speed limit allows."""
        vmax = min(self.max_joint_speed, self.servo_speed_limit())
        return max([1.875 * abs(d) / vmax for d in dists] + [self.min_duration])

    def publish_move(self, **kw):
        self.move_pub.publish(String(data=json.dumps(kw, separators=(',', ':'))))

    def stop_move(self, why, soft=True):
        """Stop whatever motion is running (move_to or trajectory).
        soft: brake smoothly to a stop over stop_time (cancel, a new move). Otherwise stop at the last streamed point
        at once (something else is taking over, or something is wrong)."""
        if not soft:
            self.hard_stops += 1
        if self.motion_active:
            self.stop_soft = soft
            self.move_gen += 1
            self.get_logger().warn(f'move stopped: {why}' + (' (braking)' if soft else ''))
            if self.enable_commands:
                self.publish_move(state='stopped', reason=why)

    def start_motion(self, why):
        """Stop any running motion (braking it), wait until it has stopped, and claim a generation number."""
        self.stop_move(why)
        self.move_gen += 1
        self.motion_active = True
        if not self.stream_idle.wait(timeout=self.stop_time + 0.5):
            self.get_logger().warn('previous motion did not finish braking in time')
        return self.move_gen

    def brake(self, p, v):
        """Bring a stream moving at velocity v (rad/s) at position p (commanded, URDF) smoothly to rest: speed falls
        as 1 - minjerk over stop_time, covering v * stop_time / 2. A hard stop interrupts it."""
        hard0 = self.hard_stops
        cap = self.stream_cap(max(abs(x) for x in v.values()))
        Tb = self.stop_time
        period = 1.0 / self.stream_rate
        t0 = time.monotonic()
        k = 1
        while True:
            u = min(1.0, k * period / Tb)
            g = u - (2.5 * u ** 4 - 3 * u ** 5 + u ** 6)     # integral of (1 - minjerk) from 0 to u
            if self.hard_stops != hard0 or time.monotonic() - self.last_fb_time > 0.5:
                return
            cmd = self.build_command({n: p[n] + v[n] * Tb * g for n in p}, quiet=True)
            if cmd is None:
                return
            cmd['T'] = self.stream_t
            cmd['spd'] = cap
            cmd['acc'] = self.stream_acc
            self.write(cmd)
            if u >= 1.0:
                return
            k += 1
            delay = t0 + k * period - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    def end_motion(self, gen):
        if gen == self.move_gen:
            self.motion_active = False

    def ready_to_move(self, names=()):
        """None if motion is allowed now (of the joints in names), else why not."""
        if not self.last_fw or time.monotonic() - self.last_fb_time > 1.0:
            return 'no recent feedback'
        if self.limp:
            return f'joints are limp {sorted(self.limp)}; turn torque on first'
        if self.gripper_joint in names and not self.gripper_homed:
            return self.unhomed_why()
        return None

    def unhomed_why(self):
        return ('gripper is being homed' if self.homing else
                'gripper not homed (its zero is unknown); call /roarm/home_gripper')

    def on_move_to(self, req, resp):
        resp.success = False
        if len(req.joints) != len(req.positions) or not req.joints:
            resp.message = 'joints and positions must be non-empty and the same length'
            return resp
        bad = [n for n in req.joints if n not in self.by_name or not self.by_name[n].cmd]
        if bad:
            resp.message = f'unknown joints or joints without a command key: {bad}'
            return resp
        why = self.ready_to_move(req.joints)
        if why:
            resp.message = why
            return resp
        if not 0 <= req.duration <= 60:
            resp.message = 'duration must be 0-60 s'
            return resp
        goals = {}
        for n, x in zip(req.joints, req.positions):
            j = self.by_name[n]
            goals[n] = min(max(float(x), j.min), j.max)
            if goals[n] != x:
                self.get_logger().warn(f'{n}: {x:.3f} clamped to {goals[n]:.3f}')
        gen = self.start_motion('new move_to')
        carry = {n: self.move_offset.get(n, 0.0) for n in goals}
        start = {n: self.commanded(self.by_name[n]) - carry[n] for n in goals}   # intended start
        T, slowest = self.move_duration({n: goals[n] - start[n] for n in goals}, req.duration)
        plan = MinJerkPlan(start, goals, T)

        def run():
            try:
                self.execute_plan(gen, plan, carry)
            finally:
                self.end_motion(gen)
        threading.Thread(target=run, daemon=True).start()
        resp.success = True
        resp.duration = T
        resp.message = f'moving {list(goals)} over {T:.2f} s'
        if T > req.duration > 0:
            lim = (self.by_name[slowest].max_speed or self.max_joint_speed) if slowest else None
            resp.message += (f' (asked for {req.duration:.2f} s; '
                             + (f'{slowest} is limited to {lim:g} rad/s)' if slowest else 'shortest move allowed)'))
            self.get_logger().warn(resp.message)
        return resp

    def stream(self, gen, plan, state, carry=None, track=False, on_tick=None):
        """Stream a plan (motion.MinJerkPlan / SplinePlan: pos(n, t), vel(n, t), T, joints, goal) to the arm.
        carry: offsets (commanded - intended) at the start. Without tracking they fade out along the plan; with
        tracking they are the starting estimate, which tracking then adjusts (sag changes along the way).
        track: in-motion sag correction. Each tick the arm is compared with where the plan was track_delay ago,
        and track_gain * error * dt is added to that joint's offset, weighted by how fast the plan moves the joint
        (fading to nothing near standstill, where static friction would make it hunt). The offset is then held.
        on_tick(t, plan): called about 10 times a second; return a string to abort with that reason.
        A soft stop (stop_move) brakes the stream to rest; a hard stop leaves it at the last streamed point.
        Returns the final commanded positions, or None if stopped."""
        self.stream_idle.clear()
        try:
            return self._stream(gen, plan, state, carry, track, on_tick)
        finally:
            self.stream_idle.set()

    def _stream(self, gen, plan, state, carry, track, on_tick):
        period = 1.0 / self.stream_rate
        carry = carry or {}
        joints = plan.joints
        T = plan.T
        gain = self.track_gain if track else 0.0
        cap = self.stream_cap(max(plan.peak_speed(n) for n in joints))
        integ = {n: (carry.get(n, 0.0) if gain > 0 and self.by_name[n].track else 0.0) for n in joints}
        fade = {n: (0.0 if gain > 0 and self.by_name[n].track else carry.get(n, 0.0)) for n in joints}
        t0 = time.monotonic()
        k = 0
        tick_every = max(1, int(round(self.stream_rate / 10)))
        last_out, last_v = None, None

        def stopped():
            if self.stop_soft and last_out is not None:
                self.brake(last_out, last_v)
            return None
        self.publish_move(state=state, duration=round(T, 3), goal={n: round(v, 4) for n, v in plan.goal.items()},
                          **({'track_gain': gain} if track else {}))
        while True:
            if gen != self.move_gen:
                return stopped()
            if time.monotonic() - self.last_fb_time > 0.5:
                self.get_logger().error('feedback stopped during a move; stopping')
                self.publish_move(state='stopped', reason='feedback stopped')
                return None
            t = min(k * period, T)
            s = t / T if T > 0 else 1.0
            if on_tick is not None and k % tick_every == 0:
                why = on_tick(t, plan)
                if why:
                    self.publish_move(state='stopped', reason=why)
                    return stopped()
            if gain > 0:
                for n in joints:
                    j = self.by_name[n]
                    if not j.track or j.fb not in self.last_fw:
                        continue
                    w = min(1.0, abs(plan.vel(n, t)) / self.track_fade)
                    e = plan.pos(n, max(0.0, t - self.track_delay)) - self.measured(j)
                    integ[n] += gain * e * period * w
                    integ[n] = min(max(integ[n], -self.max_correction), self.max_correction)
            out = {n: plan.pos(n, t) + fade[n] * (1 - minjerk(s)) + integ[n] for n in joints}
            if gen != self.move_gen:
                return stopped()
            cmd = self.build_command(out, quiet=True)
            if cmd is None:
                self.publish_move(state='stopped', reason='command refused (see log)')
                return None
            cmd['T'] = self.stream_t
            cmd['spd'] = cap
            cmd['acc'] = self.stream_acc
            self.write(cmd)
            last_out, last_v = out, {n: plan.vel(n, t) for n in joints}
            if track:
                self.move_offset = {n: out[n] - plan.pos(n, t) for n in joints}
            if t >= T:
                return out
            k += 1
            delay = t0 + k * period - time.monotonic()
            if delay > 0:
                time.sleep(delay)

    def wait(self, gen, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            if gen != self.move_gen:
                return False
            time.sleep(0.01)
        return True

    def get_stream_stats(self):
        """Firmware T:215 counters, or None (older firmware, or no reply)."""
        if self.stream_t != 215:
            return None
        self.stream_stats = None
        self.write({'T': 216})
        end = time.monotonic() + 0.3
        while self.stream_stats is None and time.monotonic() < end:
            time.sleep(0.01)
        return self.stream_stats

    def execute_plan(self, gen, plan, carry, label='move', on_tick=None):
        """Stream the plan with tracking, then make up to max_corrections correction moves.
        Returns {'state': 'done', 'error': {...}, ...} or {'state': 'stopped'}."""
        goals = plan.goal
        stats0 = self.get_stream_stats()
        t_begin = time.monotonic()
        cmd = self.stream(gen, plan, 'moving', carry=carry, track=True, on_tick=on_tick)
        if cmd is None:
            return {'state': 'stopped'}
        tracked = {n: round(cmd[n] - goals[n], 4) for n in goals}   # offset built up during the move
        corrections = 0
        stuck = {n: 0 for n in goals}   # passes in a row a joint did not move after a correction
        before = {}
        while True:
            if not self.wait(gen, self.settle_time):
                return {'state': 'stopped'}
            now = {n: self.measured(self.by_name[n]) for n in goals}
            for n in before:
                stuck[n] = stuck[n] + 1 if abs(now[n] - before[n]) < 1.5 * STEP_RAD else 0
            err = {n: goals[n] - now[n] for n in goals}
            todo = {n: e for n, e in err.items() if self.by_name[n].correct and abs(e) > self.correct_tol}
            if not todo or corrections >= self.max_corrections:
                break
            corrections += 1
            new = dict(cmd)
            before = {n: now[n] for n in todo}
            for n, e in todo.items():
                j = self.by_name[n]
                # A joint that did not move last time is held by static friction: push harder.
                x = cmd[n] + e * self.boost[min(stuck[n], len(self.boost) - 1)]
                x = min(max(x, goals[n] - self.max_correction), goals[n] + self.max_correction)
                new[n] = min(max(x, j.min), j.max)
            Tc = self.plan_duration([new[n] - cmd[n] for n in new])
            if self.stream(gen, MinJerkPlan(cmd, new, Tc), f'correcting {corrections}') is None:
                return {'state': 'stopped'}
            cmd = new
            self.move_offset = {n: cmd[n] - goals[n] for n in goals}
        errs = {n: round(e, 4) for n, e in err.items()}
        worst = max(abs(e) for e in err.values())
        self.move_offset = {n: cmd[n] - goals[n] for n in goals}
        stats1 = self.get_stream_stats()
        stream = {k: stats1[k] - stats0[k] for k in ('rx', 'applied', 'dropped')} if stats0 and stats1 else None
        secs = round(time.monotonic() - t_begin, 2)
        self.publish_move(state='done', what=label, stream=stream, seconds=secs, corrections=corrections,
                          error=errs, error_deg_max=round(math.degrees(worst), 2), tracked_offset=tracked,
                          offset={n: round(v, 4) for n, v in self.move_offset.items()})
        self.get_logger().info(f'{label} done in {secs:.2f} s, {corrections} corrections, errors {errs}')
        return {'state': 'done', 'error': err, 'corrections': corrections, 'seconds': secs}

    # ---- jog (/roarm/jog: joystick speeds) ----
    def on_jog(self, msg):
        if len(msg.velocity) != len(msg.name):
            self.get_logger().warn('jog: name and velocity must be the same length', throttle_duration_sec=5.0)
            return
        want = {}
        for n, v in zip(msg.name, msg.velocity):
            j = self.by_name.get(n)
            if j is None or not j.cmd or not math.isfinite(v):
                self.get_logger().warn(f'jog: ignoring {n} (unknown, no command key or not a number)',
                                       throttle_duration_sec=5.0)
                continue
            if v != 0.0:
                want[n] = float(v)
        with self.jog_lock:
            self.jog_want = want
            self.jog_time = time.monotonic()
            start = bool(want) and not self.jog_running
            if start:
                why = 'gripper is being homed' if self.homing else self.ready_to_move(list(want))
                if why:
                    self.get_logger().warn(f'jog refused: {why}', throttle_duration_sec=2.0)
                    return
                self.jog_running = True
        if start:
            threading.Thread(target=self.jog_loop, daemon=True).start()

    def jog_loop(self):
        """Stream jog speeds until they have all been 0 for a moment. Each tick every jogged joint's speed moves
        towards the asked speed by at most jog_accel * dt, and its commanded position moves by speed * dt."""
        gen = self.start_motion('jog')
        self.stream_idle.clear()
        period = 1.0 / self.stream_rate
        pos, vel = {}, {}             # jogged joints: commanded position (URDF), current speed
        idle_since = None
        self.move_offset = {}
        self.publish_move(state='jogging')
        try:
            t_next = time.monotonic()
            while True:
                if gen != self.move_gen:
                    if self.stop_soft and pos:
                        self.brake(pos, vel)
                    return
                if time.monotonic() - self.last_fb_time > 0.5:
                    self.get_logger().error('feedback stopped while jogging; stopping')
                    self.publish_move(state='stopped', reason='feedback stopped')
                    return
                with self.jog_lock:
                    fresh = time.monotonic() - self.jog_time <= self.jog_timeout
                    want = dict(self.jog_want) if fresh else {}
                for n in want:
                    if n not in pos:
                        if self.ready_to_move([n]):
                            continue      # e.g. the gripper while it isn't homed
                        pos[n] = self.commanded(self.by_name[n])
                        vel[n] = 0.0
                # Speed caps and the acceleration limit scale all joints together, so the speeds keep their
                # proportions (a Cartesian jog from MoveIt Servo stays on its line while it speeds up or brakes).
                vmax = {n: min(self.by_name[n].max_speed or self.max_joint_speed, self.servo_speed_limit())
                        for n in pos}
                s = min([1.0] + [vmax[n] / abs(v) for n, v in want.items() if n in pos and v])
                target = {n: want.get(n, 0.0) * s for n in pos}
                worst = max([abs(target[n] - vel[n]) for n in pos] + [0.0])
                k = min(1.0, self.jog_accel * period / worst) if worst > 0 else 1.0
                for n in pos:
                    j = self.by_name[n]
                    vel[n] += (target[n] - vel[n]) * k
                    p = pos[n] + vel[n] * period
                    if not j.min <= p <= j.max:
                        p, vel[n] = min(max(p, j.min), j.max), 0.0
                    pos[n] = p
                moving = any(abs(v) > 1e-9 for v in vel.values())
                if moving or want:
                    idle_since = None
                    cmd = self.build_command(pos, quiet=True)
                    if cmd is None:
                        self.publish_move(state='stopped', reason='jog command refused (see log)')
                        return
                    cmd['T'] = self.stream_t
                    cmd['spd'] = self.stream_cap(max([abs(v) for v in vel.values()] + [0.0]))
                    cmd['acc'] = self.stream_acc
                    self.write(cmd)
                else:
                    idle_since = idle_since or time.monotonic()
                    if time.monotonic() - idle_since > 0.5:
                        self.publish_move(state='done', what='jog',
                                          position={n: round(p, 4) for n, p in pos.items()})
                        return
                t_next += period
                delay = t_next - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    t_next = time.monotonic()
        finally:
            self.stream_idle.set()
            self.end_motion(gen)
            with self.jog_lock:
                self.jog_running = False

    # ---- FollowJointTrajectory action (for MoveIt and other ROS tools) ----
    def on_traj_goal(self, goal):
        return GoalResponse.ACCEPT    # checked in execute, which can return a proper error code

    def on_traj_cancel(self, goal_handle):
        return CancelResponse.ACCEPT

    def on_traj_accepted(self, goal_handle):
        # A new trajectory replaces a running one (as ros2_control's joint_trajectory_controller does).
        with self.traj_lock:
            old = self.traj_goal
            self.traj_goal = goal_handle
        if old is not None and old.is_active:
            self.traj_replaced = old
            self.stop_move('new trajectory')
        goal_handle.execute()

    def traj_fail(self, goal_handle, code, text):
        self.get_logger().warn(f'trajectory refused or failed: {text}')
        goal_handle.abort()
        return FollowJointTrajectory.Result(error_code=code, error_string=text)

    def on_traj_execute(self, goal_handle):
        R = FollowJointTrajectory.Result
        g = goal_handle.request
        tr = g.trajectory
        names = list(tr.joint_names)
        if not names or not tr.points:
            return self.traj_fail(goal_handle, R.INVALID_GOAL, 'empty trajectory')
        bad = [n for n in names if n not in self.by_name or not self.by_name[n].cmd]
        if bad or len(set(names)) != len(names):
            return self.traj_fail(goal_handle, R.INVALID_JOINTS, f'unknown, duplicate or uncommandable joints: {bad or names}')
        why = self.ready_to_move(names)
        if why:
            return self.traj_fail(goal_handle, R.INVALID_GOAL, why)
        # waypoints
        times, pos, vel, acc = [], [], [], []
        have_vel = all(len(p.velocities) == len(names) for p in tr.points)
        have_acc = have_vel and all(len(p.accelerations) == len(names) for p in tr.points)
        for i, p in enumerate(tr.points):
            if len(p.positions) != len(names):
                return self.traj_fail(goal_handle, R.INVALID_GOAL, f'point {i} has {len(p.positions)} positions for {len(names)} joints')
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            if times and t <= times[-1]:
                return self.traj_fail(goal_handle, R.INVALID_GOAL, f'point {i}: times must increase')
            for n, x in zip(names, p.positions):
                j = self.by_name[n]
                if not j.min - 1e-6 <= x <= j.max + 1e-6:
                    return self.traj_fail(goal_handle, R.INVALID_GOAL, f'point {i}: {n} = {x:.3f} is outside [{j.min}, {j.max}]')
            times.append(t)
            pos.append(dict(zip(names, map(float, p.positions))))
            vel.append(dict(zip(names, map(float, p.velocities))) if have_vel else None)
            acc.append(dict(zip(names, map(float, p.accelerations))) if have_acc else None)
        # wait for a start time in the future
        st = tr.header.stamp
        if st.sec or st.nanosec:
            delay = (st.sec + st.nanosec * 1e-9) - self.get_clock().now().nanoseconds * 1e-9
            if delay > 0:
                if delay > 10:
                    return self.traj_fail(goal_handle, R.INVALID_GOAL, f'start time is {delay:.1f} s away')
                time.sleep(delay)
        gen = self.start_motion('trajectory')     # brakes a running motion to rest first
        # start from where the arm is (intended position, without the sag offset we are holding)
        carry = {n: self.move_offset.get(n, 0.0) for n in names}
        start = {n: self.commanded(self.by_name[n]) - carry[n] for n in names}
        far = {n: round(pos[0][n] - start[n], 3) for n in names if abs(pos[0][n] - start[n]) > self.traj_start_tol}
        if times[0] == 0.0:
            if far:
                self.end_motion(gen)
                return self.traj_fail(goal_handle, R.INVALID_GOAL,
                                      f'first point (t=0) is too far from where the arm is: {far} rad')
            # start where the arm is: SplinePlan fades the small difference from MoveIt's start out over the path
        else:
            times.insert(0, 0.0)
            pos.insert(0, dict(start))
            vel.insert(0, {n: 0.0 for n in names} if have_vel else None)
            acc.insert(0, {n: 0.0 for n in names} if have_acc else None)
        try:
            plan = SplinePlan(times, pos, vel if have_vel else None, acc if have_acc else None, start=start)
        except ValueError as e:
            self.end_motion(gen)
            return self.traj_fail(goal_handle, R.INVALID_GOAL, str(e))
        vmax = self.servo_speed_limit()
        fast = {n: round(plan.peak_speed(n), 3) for n in names if plan.peak_speed(n) > vmax}
        if fast:
            self.end_motion(gen)
            return self.traj_fail(goal_handle, R.INVALID_GOAL,
                                  f'too fast for the servo speed limit ({vmax:.2f} rad/s): peak speeds {fast}')
        # tolerances (0 or absent = default / not checked)
        path_tol = {t.name: t.position for t in g.path_tolerance if t.position > 0}
        goal_tol = {n: self.traj_goal_tol for n in names}
        goal_tol.update({t.name: t.position for t in g.goal_tolerance if t.position > 0})
        fb = FollowJointTrajectory.Feedback(joint_names=names)
        path_broken = []

        def on_tick(t, plan):
            if goal_handle.is_cancel_requested:
                return 'trajectory cancelled'
            now = self.get_clock().now().to_msg()
            des = [plan.pos(n, t) for n in names]
            act = [self.measured(self.by_name[n]) for n in names]
            fb.header.stamp = now
            fb.desired = JointTrajectoryPoint(positions=des, velocities=[plan.vel(n, t) for n in names])
            fb.actual = JointTrajectoryPoint(positions=act)
            fb.error = JointTrajectoryPoint(positions=[d - a for d, a in zip(des, act)])
            goal_handle.publish_feedback(fb)
            for n, d, a in zip(names, des, act):
                if n in path_tol and abs(d - a) > path_tol[n]:
                    path_broken.append(f'{n} off by {d - a:+.4f} rad at t={t:.2f} s (tolerance {path_tol[n]})')
                    return 'path tolerance violated'
            return None

        try:
            res = self.execute_plan(gen, plan, carry, label='trajectory', on_tick=on_tick)
        finally:
            self.end_motion(gen)
        if res['state'] != 'done':
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return R(error_code=R.SUCCESSFUL, error_string='cancelled; braked to a stop')
            if path_broken:
                goal_handle.abort()
                return R(error_code=R.PATH_TOLERANCE_VIOLATED, error_string=path_broken[0])
            goal_handle.abort()
            if self.traj_replaced is goal_handle:
                return R(error_code=R.INVALID_GOAL, error_string='replaced by a new trajectory')
            return R(error_code=R.INVALID_GOAL,
                     error_string='stopped by another command (move_to, joint_command, set_torque), a reboot or lost feedback')
        off = {n: round(e, 4) for n, e in res['error'].items() if abs(e) > goal_tol.get(n, self.traj_goal_tol)}
        if off:
            goal_handle.abort()
            return R(error_code=R.GOAL_TOLERANCE_VIOLATED, error_string=f'final errors over tolerance: {off} rad')
        goal_handle.succeed()
        return R(error_code=R.SUCCESSFUL,
                 error_string=f"done in {res['seconds']} s, {res['corrections']} corrections")

    # ---- GripperCommand action (MoveIt's gripper interface) ----
    def on_grip_execute(self, goal_handle):
        """Move the gripper smoothly to command.position (rad, URDF). command.max_effort: gripper servo torque limit
        (1-1000, the firmware boots with 300; 0 = leave as is). Stopping short of the target (holding something)
        is reported as stalled and still counts as success."""
        Res = GripperCommand.Result
        j = self.by_name[self.gripper_joint]
        cmd = goal_handle.request.command
        why = self.ready_to_move([j.name])
        if why:
            self.get_logger().warn(f'gripper command refused: {why}')
            goal_handle.abort()
            return Res(position=self.measured(j) if self.last_fw else 0.0)
        target = min(max(float(cmd.position), j.min), j.max)
        if cmd.max_effort > 0:
            tor = int(min(max(cmd.max_effort, 1), 1000))
            if tor != self.gripper_torque:
                self.write({'T': 107, 'tor': tor})
                self.gripper_torque = tor
                time.sleep(0.05)
        gen = self.start_motion('gripper command')
        start = self.commanded(j)
        T = self.plan_duration([target - start])
        fb = GripperCommand.Feedback()

        def on_tick(t, plan):
            if goal_handle.is_cancel_requested:
                return 'gripper command cancelled'
            fb.position = self.measured(j)
            fb.effort = float(self.last_fw.get(j.load, 0.0)) if j.load else 0.0
            goal_handle.publish_feedback(fb)
            return None

        try:
            res = self.execute_plan(gen, MinJerkPlan({j.name: start}, {j.name: target}, T), {}, label='gripper',
                                    on_tick=on_tick)
        finally:
            self.end_motion(gen)
        pos = self.measured(j)
        effort = float(self.last_fw.get(j.load, 0.0)) if j.load else 0.0
        reached = abs(pos - target) <= self.gripper_tol
        out = Res(position=pos, effort=effort, reached_goal=reached, stalled=not reached)
        if res['state'] != 'done':
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return out
        goal_handle.succeed()
        self.get_logger().info(f'gripper at {pos:.3f} rad (target {target:.3f}): '
                               + ('reached' if reached else f'stalled, holding (load {effort:.0f})'))
        return out

    # ---- gripper stall homing ----
    def on_home_gripper(self, req, resp):
        self.home_pending = False
        resp.success, resp.message = self.home_gripper('/roarm/home_gripper')
        return resp

    def home_gripper(self, why):
        """Close the gripper at the homing torque limit until it stalls, make that URDF 0 (closed), restore
        run_torque and open to the tool's open position. Until it succeeds, gripper commands are refused.
        Returns (success, message)."""
        if not self.home_lock.acquire(blocking=False):
            return False, 'gripper homing is already running'
        try:
            why_not = self.ready_to_move()
            if why_not:
                self.get_logger().error(f'gripper homing ({why}) not started: {why_not}')
                return False, why_not
            self.homing = True
            self.gripper_homed = False
            gen = self.start_motion(f'gripper homing ({why})')
            try:
                ok, msg = self._home_close(gen, why)
                if ok and self.home_cfg.open is not None:
                    j = self.by_name[self.gripper_joint]
                    target = min(max(self.home_cfg.open, j.min), j.max)
                    res = self.execute_plan(gen, MinJerkPlan({j.name: 0.0}, {j.name: target},
                                                             self.plan_duration([target])), {}, label='gripper open')
                    if res['state'] == 'done':
                        msg += f'; opened to {self.measured(j):.3f} rad'
                    else:
                        msg += '; opening was stopped by another command'
            finally:
                self.end_motion(gen)
                self.homing = False
            # (one call per severity: rclpy refuses a call site whose severity changes between calls)
            if ok:
                self.get_logger().warn(msg)
            else:
                self.get_logger().error(msg)
            return ok, msg
        finally:
            self.home_lock.release()

    def _home_close(self, gen, why):
        """The closing part of home_gripper. Returns (success, message)."""
        h = self.home_cfg
        j = self.by_name[self.gripper_joint]
        spd = max(1, round(h.speed / STEP_RAD))
        self.stream_idle.clear()      # a command that stops homing waits until the gripper is held

        def hold(reason):
            # aim where it is (not on into whatever it is pushing against), and leave the zero unknown
            fw = float(self.last_fw[j.fb])
            self.write({'T': 101, 'joint': int(j.fw_joint), 'rad': round(fw, 4), 'spd': spd, 'acc': self.acc})
            self.targets[j.cmd] = round(fw, 4)
            self.write({'T': 107, 'tor': h.run_torque})
            self.gripper_torque = h.run_torque
            self.publish_move(state='stopped', what='gripper homing', reason=reason)
            return False, f'gripper homing ({why}) failed, holding where it is: {reason}'

        try:
            self.write({'T': 107, 'tor': h.torque})
            self.gripper_torque = h.torque
            time.sleep(0.1)
            fw0 = float(self.last_fw[j.fb])
            # Closing is towards URDF min. Aim at the firmware's clamp in that direction: it should stall first.
            close_dir = -1.0 if j.sign > 0 else 1.0
            target = (FW_HAND_MAX if close_dir > 0 else FW_HAND_MIN) - close_dir * STEP_RAD
            travel = (target - fw0) * close_dir
            if travel <= 3 * STEP_RAD:
                return hold('already at the firmware clamp (servo steps 700-3396) in the closing direction; '
                            'calibrate the servo middle with the jaws near closed')
            timeout = 1.5 * travel / h.speed + 3.0
            self.publish_move(state='homing gripper', torque=h.torque, speed=h.speed)
            self.get_logger().info(f'gripper homing ({why}): closing at torque {h.torque}, {h.speed} rad/s')
            self.write({'T': 101, 'joint': int(j.fw_joint), 'rad': round(target, 4), 'spd': spd, 'acc': self.acc})
            self.targets[j.cmd] = round(target, 4)
            t0 = time.monotonic()
            hist = []
            while True:
                time.sleep(0.02)
                if gen != self.move_gen:
                    return hold('stopped by another command or an ESP32 reboot')
                now = time.monotonic()
                if now - self.last_fb_time > 0.5:
                    return hold('feedback stopped')
                fw = float(self.last_fw[j.fb])
                hist = [(t, x) for t, x in hist if now - t <= h.stall_time] + [(now, fw)]
                if abs(fw - target) <= 3 * STEP_RAD:
                    return hold('reached the firmware clamp without stalling (wrong closing direction, '
                                'or the servo middle is far from closed)')
                xs = [x for _, x in hist]
                if now - t0 >= h.stall_time + 0.3 and max(xs) - min(xs) <= h.stall_steps * STEP_RAD:
                    break      # (the first 0.3 s are for it to start moving)
                if now - t0 > timeout:
                    return hold(f'did not stall within {timeout:.1f} s')
            # Stalled: stop pushing, and make this URDF 0.
            self.write({'T': 101, 'joint': int(j.fw_joint), 'rad': round(fw, 4), 'spd': spd, 'acc': self.acc})
            self.targets[j.cmd] = round(fw, 4)
            j.offset = -j.sign * fw
            self.move_offset.pop(j.name, None)
            # The firmware clamp may stop the gripper short of the tool's max.
            reach = max(j.to_urdf(FW_HAND_MIN), j.to_urdf(FW_HAND_MAX))
            j.max = min(self.grip_max_cfg, reach)
            if j.max < self.grip_max_cfg:
                self.get_logger().warn(f'the firmware clamp limits the gripper to {j.max:.3f} rad (tool max '
                                       f'{self.grip_max_cfg}); calibrate the servo middle with the jaws near closed')
            self.write({'T': 107, 'tor': h.run_torque})
            self.gripper_torque = h.run_torque
            self.gripper_homed = True
            moved = abs(fw - fw0)
            return True, (f'gripper homed ({why}): stalled after {moved:.3f} rad ({moved / STEP_RAD:.0f} steps) at '
                          f'firmware {fw:.4f} rad = URDF 0, load {self.last_fw.get(j.load, "?")}; '
                          f'torque limit now {h.run_torque}')
        finally:
            self.stream_idle.set()

    # ---- torque / calibration ----
    def on_set_torque(self, req, resp):
        self.stop_move('set_torque', soft=False)
        self.stream_idle.wait(timeout=0.2)
        self.move_offset = {}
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
                if j.cmd and j.fb in self.last_fw:
                    # T:211 makes the servo hold where it is: that is now its goal
                    self.targets[j.cmd] = round(float(self.last_fw[j.fb]), 4)
                elif j.cmd:
                    self.targets.pop(j.cmd, None)
            else:
                self.limp.add(n)
        state = 'holding' if req.enable else 'LIMP (support it)'
        self.get_logger().warn(f'torque {"on" if req.enable else "off"}: {list(req.joints)} now {state}')
        resp.success = True
        resp.message = f'{list(req.joints)} {state}; limp now: {sorted(self.limp)}'
        return resp

    def on_calibrate(self, req, resp):
        self.stop_move('calibrate', soft=False)
        self.stream_idle.wait(timeout=0.2)
        self.move_offset = {}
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
        if req.joint == self.gripper_joint and self.home_cfg:
            self.gripper_homed = False      # the servo's middle moved, so the homed zero is gone
            msg += ' The gripper needs homing again: /roarm/home_gripper.'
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
    executor = MultiThreadedExecutor(num_threads=4)   # the trajectory action blocks while it runs
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
