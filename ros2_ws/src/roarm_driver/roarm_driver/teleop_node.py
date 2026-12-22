"""roarm_teleop: drive the arm from the FranksWorkshop HID controller (or another joystick) through the driver.

Reads the joystick device (/dev/input/js*) directly, so axis and button numbers are the kernel's, as in
config/teleop.yaml. Publishes:
  /roarm/jog            sensor_msgs/JointState  (joint speeds while a stick is enabled: from the sticks in joint mode,
                                                 from MoveIt Servo in Cartesian mode)
  <servo_node>/delta_twist_cmds  geometry_msgs/TwistStamped  (Cartesian mode: hand_link twist, base frame)
  /joy                  sensor_msgs/Joy         (raw controls scaled to -1..1, for recording and Foxglove)
  /roarm/teleop_state   std_msgs/String         (JSON: connected, active sticks, mode, speed, gripper)
Uses /roarm/move_to (home button), /gripper_controller/gripper_cmd (slider), and in Cartesian mode MoveIt Servo
(roarm_moveit_config servo.launch.py): its output /roarm/servo_velocities is forwarded to /roarm/jog.

Safety: each stick moves the arm only while the button on top of it is held (stick_enable: hold; or toggle).
Home also needs a stick button held. The slider is ignored until it has been moved after start-up (or after the
controller reconnects). Letting go, losing the device or this node stopping all stop the arm (the driver brakes
when /roarm/jog stops arriving). An error in a tick is logged (to the log file too) and stops jogging; the node
carries on.
"""
import errno
import glob
import json
import os
import struct
import threading
import time
import traceback

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from control_msgs.action import GripperCommand
from geometry_msgs.msg import TwistStamped
from moveit_msgs.srv import ServoCommandType
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from roarm_msgs.srv import MoveTo

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
HOME_POSE = {'base_rotate': 0.0, 'shoulder_rotate': 0.0, 'elbow_rotate': 1.5708,
             'elbow_roll': 0.0, 'wrist_rotate': 0.0, 'wrist_roll': 0.0}


def rotate(q, v):
    """Vector v rotated by quaternion q (x, y, z, w)."""
    x, y, z, w = q
    # v + 2 * cross(q.xyz, cross(q.xyz, v) + w * v)
    cx = y * v[2] - z * v[1] + w * v[0]
    cy = z * v[0] - x * v[2] + w * v[1]
    cz = x * v[1] - y * v[0] + w * v[2]
    return (v[0] + 2 * (y * cz - z * cy), v[1] + 2 * (z * cx - x * cz), v[2] + 2 * (x * cy - y * cx))


class Joystick:
    """/dev/input/js* reader on its own thread. Keeps the latest raw axis and button values; reopens the device
    if it goes away. connected is False while it is missing; generation counts (re)connections."""
    def __init__(self, path, logger):
        self.path = path
        self.log = logger
        self.axes = {}
        self.buttons = {}
        self.presses = []          # button numbers pressed since last taken
        self.connected = False
        self.generation = 0
        self.lock = threading.Lock()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                fd = os.open(self.path, os.O_RDONLY)
            except OSError as e:
                self.log.warn(f'joystick {self.path}: {e.strerror}; retrying', throttle_duration_sec=10.0)
                time.sleep(1.0)
                continue
            with self.lock:
                self.axes, self.buttons, self.presses = {}, {}, []
                self.connected = True
                self.generation += 1
            self.log.info(f'joystick {self.path} opened')
            try:
                while True:
                    data = os.read(fd, 8)
                    if len(data) < 8:
                        raise OSError(errno.ENODEV, 'short read')
                    _, value, kind, num = struct.unpack('IhBB', data)
                    with self.lock:
                        if kind & JS_EVENT_AXIS:
                            self.axes[num] = value
                        elif kind & JS_EVENT_BUTTON:
                            if value and not self.buttons.get(num) and not kind & JS_EVENT_INIT:
                                self.presses.append(num)
                            self.buttons[num] = value
            except OSError as e:
                self.log.error(f'joystick {self.path} lost: {e.strerror}')
            finally:
                os.close(fd)
                with self.lock:
                    self.connected = False
            time.sleep(1.0)

    def snapshot(self):
        with self.lock:
            presses, self.presses = self.presses, []
            return self.connected, self.generation, dict(self.axes), dict(self.buttons), presses


class Leds:
    """The controller's LEDs: HID output report (report_id, one byte) on its hidraw node, found by USB id.
    Needs write access to the hidraw node (setup/99-franksworkshop-hid.rules). Writes when the byte changes,
    and every 2 s (the controller may have been reconnected). Logs once if it can't."""
    def __init__(self, cfg, logger):
        self.hid_id = cfg.get('hid_id', '0003:00001C40:000004D9')
        self.report_id = int(cfg.get('report_id', 2))
        self.log = logger
        self.fd = None
        self.last = None
        self.last_write = 0.0
        self.warned = False

    def set(self, value):
        now = time.monotonic()
        if value == self.last and now - self.last_write < 2.0:
            return
        try:
            if self.fd is None:
                path = hidraw_node(self.hid_id)
                if path is None:
                    raise OSError(errno.ENODEV, 'controller not found')
                self.fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK)
                self.log.info(f'LEDs on {path}')
                self.warned = False
            os.write(self.fd, bytes([self.report_id, value & 0xFF]))
            self.last, self.last_write = value, now
        except OSError as e:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            self.last = None
            if not self.warned:
                self.warned = True
                hint = ' (install setup/99-franksworkshop-hid.rules)' if e.errno == errno.EACCES else ''
                self.log.warn(f'LEDs: {e.strerror}{hint}; retrying quietly')

    def close(self):
        if self.fd is not None:
            try:
                os.write(self.fd, bytes([self.report_id, 0]))
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None


def hidraw_node(hid_id):
    """/dev/hidrawN of the HID device with this HID_ID (bus:vendor:product), or None."""
    for ev in glob.glob('/sys/class/hidraw/hidraw*/device/uevent'):
        with open(ev) as f:
            if f'HID_ID={hid_id}' in f.read():
                return '/dev/' + ev.split('/')[4]
    return None


class HidBits(threading.Thread):
    """Reads chosen bits of the controller's raw input report, for controls the kernel joystick driver drops
    (the toggle switch reuses the Joint button's usage, so the kernel never reports it). Bit numbers count from
    the first data byte after the report id, least significant bit first, as in the report descriptor."""
    def __init__(self, hid_id, report_id, bits, logger):
        super().__init__(daemon=True)
        self.hid_id, self.report_id, self.bits, self.log = hid_id, report_id, bits, logger
        self.lock = threading.Lock()
        self.values = {}              # name -> 0/1; empty until a report arrives (or after a disconnect)
        self.start()

    def get(self, name):
        with self.lock:
            return self.values.get(name)

    def run(self):
        warned = False
        while True:
            try:
                path = hidraw_node(self.hid_id)
                if path is None:
                    raise OSError(errno.ENODEV, 'controller not found')
                fd = os.open(path, os.O_RDONLY)
                warned = False
                try:
                    while True:
                        rep = os.read(fd, 64)
                        if not rep or rep[0] != self.report_id:
                            continue
                        v = int.from_bytes(rep[1:], 'little')
                        with self.lock:
                            self.values = {n: (v >> b) & 1 for n, b in self.bits.items()}
                finally:
                    os.close(fd)
            except OSError as e:
                with self.lock:
                    self.values = {}
                if not warned:
                    warned = True
                    hint = ' (install setup/99-franksworkshop-hid.rules)' if e.errno == errno.EACCES else ''
                    self.log.warn(f'raw HID input: {e.strerror}{hint}; retrying quietly')
                time.sleep(1.0)


class Teleop(Node):
    def __init__(self):
        super().__init__('roarm_teleop')
        self.declare_parameter('config', '')
        self.declare_parameter('joint_map', '')       # the driver's, for the tool's gripper open position
        self.declare_parameter('end_effector', '')
        path = self.get_parameter('config').value
        if not path:
            raise RuntimeError('config parameter (path to teleop.yaml) is required')
        with open(path) as f:
            self.cfg = c = yaml.safe_load(f)
        self.axis_cal = {int(k): v for k, v in c['axes'].items()}
        self.expo = float(c.get('expo', 1.0))
        self.sticks = {name: int(s['button']) for name, s in c['sticks'].items()}
        self.stick_mode = c.get('stick_enable', 'hold')
        if self.stick_mode not in ('hold', 'toggle'):
            raise RuntimeError("stick_enable must be 'hold' or 'toggle'")
        self.joint_map = c['joint_mode']
        bad = [m for m in self.joint_map if m.get('stick') not in self.sticks]
        if bad:
            raise RuntimeError(f'joint_mode entries need stick: one of {list(self.sticks)}: {bad}')
        self.grip = c['gripper']
        self.grip_open = self.tool_open_position()
        self.btn = {k: c.get(k) for k in ('home_button', 'joint_button', 'world_button')}
        sp = c.get('speed_switch')
        self.raw = HidBits(sp.get('hid_id', '0003:00001C40:000004D9'), int(sp.get('report_id', 1)),
                           {'speed': int(sp['report_bit'])}, self.get_logger()) if sp else None

        self.toggled = set()          # sticks switched on (stick_enable: toggle)
        self.fast = False
        self.mode = 'joint'
        self.js_generation = None
        self.slider_start = None      # slider position when it was last (re)armed; it acts once moved from here
        self.slider_live = False
        self.grip_state = None        # 'open' / 'close' / None (nothing sent yet)
        self.grip_effort = 0
        self.grip_sent = 0.0
        self.jogging = False
        self.errors = 0
        cart = self.cart = c.get('cartesian_mode')
        self.servo_vel, self.servo_vel_time = None, 0.0
        self.servo_ready = False       # Servo switched to twist commands and unpaused
        self.servo_asked = 0.0

        self.js = Joystick(c['device'], self.get_logger())
        self.jog_pub = self.create_publisher(JointState, 'roarm/jog', 10)
        self.joy_pub = self.create_publisher(Joy, 'joy', 10)
        self.state_pub = self.create_publisher(String, 'roarm/teleop_state', 10)
        self.led_cfg = c.get('leds')
        self.leds = Leds(self.led_cfg, self.get_logger()) if self.led_cfg else None
        self.homing_since = None      # home button pressed; the home LED is lit until the move is done
        self.home_moving = False
        self.js_time = 0.0            # last /joint_states (the system is up while it arrives)
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 1)
        self.create_subscription(String, 'roarm/move_state', self.on_move_state, 10)
        self.move_cli = self.create_client(MoveTo, 'roarm/move_to')
        self.grip_cli = ActionClient(self, GripperCommand, 'gripper_controller/gripper_cmd')
        if cart:
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            sn = cart.get('servo_node', '/servo_node')
            self.twist_pub = self.create_publisher(TwistStamped, f'{sn}/delta_twist_cmds', 10)
            self.servo_type_cli = self.create_client(ServoCommandType, f'{sn}/switch_command_type')
            self.servo_pause_cli = self.create_client(SetBool, f'{sn}/pause_servo')
            self.create_subscription(Float64MultiArray, cart.get('velocities_topic', '/roarm/servo_velocities'),
                                     self.on_servo_velocities, 10)
        self.last_state = None
        self.create_timer(1.0 / float(c.get('rate', 30.0)), self.tick)
        how = 'hold' if self.stick_mode == 'hold' else 'press to toggle'
        self.get_logger().info(f'teleop ready: {how} a stick\'s top button ({self.sticks}) to move with it; the '
                               f'slider works once moved; gripper opens to {self.grip_open} rad')

    def tool_open_position(self):
        """The tool's homing open position from the driver's joint map, else the gripper's max."""
        jm, tool = self.get_parameter('joint_map').value, self.get_parameter('end_effector').value
        if not jm:
            return float(self.grip.get('open_position', 1.2))
        with open(jm) as f:
            m = yaml.safe_load(f)
        grip = next((d for d in m['joints'] if d['name'] == 'gripper'), {})
        t = (m.get('end_effectors') or {}).get(tool) or {}
        grip = {**grip, **(t.get('gripper') or {})}
        home = t.get('home') or {}
        return float(home['open']) if home.get('open') is not None else float(grip.get('max', 1.2))

    # ---- controls ----
    def axis(self, axes, n):
        """Calibrated axis n, -1..1, dead zone and expo applied."""
        cal = self.axis_cal.get(n, {})
        raw = axes.get(n, cal.get('center', 0))
        c, lo, hi = float(cal.get('center', 0)), float(cal.get('min', -32767)), float(cal.get('max', 32767))
        v = (raw - c) / (hi - c) if raw >= c else (raw - c) / (c - lo)
        v = min(max(v, -1.0), 1.0)
        dz = float(cal.get('deadzone', 0.0))
        if abs(v) <= dz:
            return 0.0
        m = (abs(v) - dz) / (1.0 - dz)
        return (m ** self.expo) * (1.0 if v > 0 else -1.0)

    def slider(self, axes):
        n = int(self.grip['axis'])
        return (axes.get(n, -32767) + 32767) / 65534.0

    def active_sticks(self, buttons):
        if self.stick_mode == 'hold':
            return {s for s, b in self.sticks.items() if buttons.get(b)}
        return set(self.toggled)

    def stop_jog(self):
        if self.jogging:
            self.jog_pub.publish(JointState(name=[], velocity=[]))    # brake now rather than at the timeout
            self.jogging = False

    def tick(self):
        try:
            self._tick()
        except Exception:
            self.errors += 1
            self.get_logger().error('teleop tick failed, jogging stopped:\n' + traceback.format_exc(),
                                    throttle_duration_sec=2.0)
            try:
                self.stop_jog()
            except Exception:
                pass

    def _tick(self):
        connected, gen, axes, buttons, presses = self.js.snapshot()
        if not connected:
            self.stop_jog()
            self.toggled.clear()
            self.publish_state(connected, set())
            return
        if gen != self.js_generation:            # (re)connected: re-arm the slider
            self.js_generation = gen
            self.slider_start = None
            self.slider_live = False
        self.publish_joy(axes, buttons)
        b = self.btn
        for p in presses:
            stick = next((s for s, sb in self.sticks.items() if sb == p), None)
            if stick and self.stick_mode == 'toggle':
                self.toggled ^= {stick}
                self.get_logger().info(f'{stick} stick {"on" if stick in self.toggled else "off"}')
            elif p == b['joint_button']:
                self.set_mode('joint')
            elif p == b['world_button']:
                self.set_mode('cartesian')
            elif p == b['home_button']:
                if self.active_sticks(buttons):
                    self.home()
                else:
                    self.get_logger().info('home needs a stick button held')
        fast = bool(self.raw and self.raw.get('speed'))      # unreadable switch: slow
        if fast != self.fast:
            self.fast = fast
            self.get_logger().info(f'speed {"fast" if fast else "slow"}')
        active = self.active_sticks(buttons)
        if active:
            self.jog(axes, active)
        else:
            self.stop_jog()
        self.gripper(axes)
        self.update_leds(connected)
        self.publish_state(connected, active)

    def set_mode(self, mode):
        if mode != self.mode:
            self.stop_jog()
            self.mode = mode
            self.servo_ready = False
            self.get_logger().info(f'mode {mode}' + (' (no cartesian_mode in the config: sticks do nothing)'
                                                     if mode == 'cartesian' and not self.cart else ''))

    def jog(self, axes, active):
        if self.mode == 'cartesian':
            self.cartesian(axes, active)
            return
        scale = float(self.cfg['fast_scale'] if self.fast else self.cfg['slow_scale'])
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for m in self.joint_map:
            if m['stick'] not in active:
                continue
            v = self.axis(axes, int(m['axis']))
            if v:
                msg.name.append(m['joint'])
                msg.velocity.append(float(m.get('sign', 1.0)) * float(m['speed']) * scale * v)
        self.jog_pub.publish(msg)     # every tick while a stick is enabled, zeros included: the driver's keep-alive
        self.jogging = True

    # ---- Cartesian mode (MoveIt Servo) ----
    def on_servo_velocities(self, msg):
        self.servo_vel, self.servo_vel_time = list(msg.data), time.monotonic()

    def servo_setup(self):
        """Ask Servo for twist commands, unpaused (again every 2 s until both have succeeded)."""
        if self.servo_ready or time.monotonic() - self.servo_asked < 2.0:
            return
        self.servo_asked = time.monotonic()
        if not (self.servo_type_cli.service_is_ready() and self.servo_pause_cli.service_is_ready()):
            self.get_logger().warn('MoveIt Servo not running (start_arm.sh --teleop starts it): Cartesian mode '
                                   'does nothing', throttle_duration_sec=10.0)
            return
        done = {}

        def check(name):
            def cb(fut):
                r = fut.result()
                done[name] = bool(r and r.success)
                if len(done) == 2:
                    self.servo_ready = all(done.values())
                    if self.servo_ready:
                        self.get_logger().info('MoveIt Servo ready for twist commands')
                    else:
                        self.get_logger().warn(f'MoveIt Servo setup failed: {done}')
            return cb
        self.servo_type_cli.call_async(ServoCommandType.Request(command_type=ServoCommandType.Request.TWIST)
                                       ).add_done_callback(check('command type'))
        self.servo_pause_cli.call_async(SetBool.Request(data=False)).add_done_callback(check('unpause'))

    def cartesian(self, axes, active):
        c = self.cart
        if not c:
            self.stop_jog()
            return
        self.servo_setup()
        scale = float(self.cfg['fast_scale'] if self.fast else self.cfg['slow_scale'])
        idx = {'x': 0, 'y': 1, 'z': 2}
        lin, ang = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for vec, maps in ((lin, c.get('linear', [])), (ang, c.get('angular', []))):
            for m in maps:
                if m['stick'] in active:
                    vec[idx[m['component']]] += float(m.get('sign', 1.0)) * float(m['speed']) * scale * \
                        self.axis(axes, int(m['axis']))
        if any(ang):
            try:       # the right stick turns the hand about its own axes: express that in the base frame
                tr = self.tf.lookup_transform(c['base_frame'], c['tool_frame'], rclpy.time.Time())
                r = tr.transform.rotation
                ang = list(rotate((r.x, r.y, r.z, r.w), ang))
            except Exception as e:
                self.get_logger().warn(f'no transform {c["base_frame"]} -> {c["tool_frame"]}: {e}',
                                       throttle_duration_sec=5.0)
                ang = [0.0, 0.0, 0.0]
        tw = TwistStamped()
        tw.header.stamp = self.get_clock().now().to_msg()
        tw.header.frame_id = c['base_frame']
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = lin
        tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = ang
        self.twist_pub.publish(tw)
        # forward Servo's joint speeds (zeros while its output is stale: the driver brakes)
        msg = JointState()
        msg.header.stamp = tw.header.stamp
        fresh = self.servo_vel is not None and \
            time.monotonic() - self.servo_vel_time <= float(c.get('velocities_timeout', 0.15))
        if fresh and self.servo_ready and len(self.servo_vel) == len(c['servo_joints']):
            for n, v in zip(c['servo_joints'], self.servo_vel):
                if v:
                    msg.name.append(n)
                    msg.velocity.append(float(v))
        self.jog_pub.publish(msg)
        self.jogging = True

    def gripper(self, axes):
        g = self.grip
        f = self.slider(axes)
        if not self.slider_live:
            if self.slider_start is None:
                self.slider_start = f
            if abs(f - self.slider_start) < float(g.get('arm_move', 0.05)):
                return
            self.slider_live = True
            self.get_logger().info('slider moved: gripper follows it now')
        now = time.monotonic()
        if f < float(g['open_below']):
            if self.grip_state != 'open':
                self.send_grip(self.grip_open, int(g['open_effort']))
                self.grip_state = 'open'
        elif f > float(g['close_above']):
            lo, hi = int(g['min_effort']), int(g['max_effort'])
            effort = int(round(lo + (f - float(g['close_above'])) / (1.0 - float(g['close_above'])) * (hi - lo)))
            effort = min(max(effort, lo), hi)
            changed = abs(effort - self.grip_effort) >= int(g['effort_step'])
            if self.grip_state != 'close' or (changed and now - self.grip_sent >= float(g['resend_period'])):
                self.send_grip(0.0, effort)
                self.grip_state = 'close'
                self.grip_effort = effort

    def send_grip(self, position, effort):
        if not self.grip_cli.server_is_ready():
            self.get_logger().warn('gripper action not available', throttle_duration_sec=5.0)
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(effort)
        self.grip_cli.send_goal_async(goal)
        self.grip_sent = time.monotonic()
        self.get_logger().info(f'gripper {"close" if position == 0.0 else "open"}: position {position:.3f}, '
                               f'torque limit {effort}')

    def home(self):
        if not self.move_cli.service_is_ready():
            self.get_logger().warn('/roarm/move_to not available')
            return
        self.stop_jog()
        req = MoveTo.Request(joints=list(HOME_POSE), positions=list(HOME_POSE.values()), duration=0.0)
        self.move_cli.call_async(req)
        self.homing_since, self.home_moving = time.monotonic(), False
        self.get_logger().info('home pose')

    # ---- LEDs ----
    def on_joint_states(self, msg):
        self.js_time = time.monotonic()

    def on_move_state(self, msg):
        if self.homing_since is None:
            return
        try:
            st = json.loads(msg.data).get('state')
        except ValueError:
            return
        if st in ('moving', 'correcting'):
            self.home_moving = True
        elif st in ('done', 'stopped') and self.home_moving:
            self.homing_since = None

    def update_leds(self, connected):
        if not self.leds or not connected:
            return
        c = self.led_cfg
        if self.homing_since is not None and time.monotonic() - self.homing_since > float(c.get('home_timeout', 15.0)):
            self.homing_since = None
        up = time.monotonic() - self.js_time < 1.0 and self.move_cli.service_is_ready()
        lit = {'joint': self.mode == 'joint', 'world': self.mode == 'cartesian',
               'home': self.homing_since is not None}
        value = 0
        for role, on in lit.items():
            if on and c.get(role) is not None:
                value |= 1 << int(c[role])
        main = c.get('main')
        if main:
            value |= int(main['up' if up else 'starting']) << int(main.get('shift', 3))
        self.leds.set(value)

    def publish_joy(self, axes, buttons):
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        na = max(axes) + 1 if axes else 0
        nb = max(buttons) + 1 if buttons else 0
        msg.axes = [axes.get(i, 0) / 32767.0 for i in range(na)]
        msg.buttons = [int(buttons.get(i, 0)) for i in range(nb)]
        self.joy_pub.publish(msg)

    def publish_state(self, connected, active):
        s = {'connected': connected, 'active': sorted(active), 'mode': self.mode,
             'speed': 'fast' if self.fast else 'slow', 'slider_live': self.slider_live, 'gripper': self.grip_state,
             'servo_ready': self.servo_ready,
             'errors': self.errors}
        if s != self.last_state:
            self.last_state = s
            self.state_pub.publish(String(data=json.dumps(s)))


def main(args=None):
    rclpy.init(args=args)
    node = Teleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_jog()
        if node.leds:
            node.leds.close()      # all LEDs off
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
