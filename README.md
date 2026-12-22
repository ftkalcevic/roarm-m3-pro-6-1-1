# RoArm-M3 Pro (custom) on a Jetson Orin Nano

A Waveshare RoArm-M3 Pro, modified with an extra **elbow (forearm) roll** joint, controlled
from a Jetson Orin Nano (JetPack 7.2.1, Ubuntu 24.04) running ROS 2 Jazzy over USB serial.
Visualised in Lichtblick (or Foxglove) on a PC through `foxglove_bridge`.

## Layout

| Path | What |
|---|---|
| `start_arm.sh` | Starts everything to run the arm (Jetson), or RViz (PC) |
| `setup/01_install_ros2_jazzy.sh` | Installs ROS 2 Jazzy ros-base, dev tools, rosdep, colcon, foxglove-bridge |
| `setup/02_read_feedback.py` | Stand-alone serial check: reads the arm's JSON feedback (sends only `{"T":105}`) |
| `firmware/RoArm-M3_custom/` | ESP32 firmware: Waveshare's 2026-07-01 release plus the custom changes (see its git history) |
| `firmware/backup/` | Full 4 MB flash image of the arm's *previous* custom firmware, with SHA-256 |
| `ros2_ws/src/roarm_description/` | URDF + meshes: `roarm_m3_custom.urdf` (this arm) and `roarm_m3.urdf` (stock M3) |
| `ros2_ws/src/roarm_driver/` | Serial driver node, joint maps, launch file, test tools |
| `ros2_ws/src/roarm_msgs/` | `JointTable` message and the driver's services |
| `ros2_ws/src/roarm_moveit_config/` | MoveIt 2 config (hand-written; no Setup Assistant) and `move_pose.py` |

`~/roarm_ws` is a symlink to `ros2_ws/` so older commands keep working.

## The arm

| Joint (URDF) | Firmware joint | Feedback key | `T:102` key | Servo IDs |
|---|---|---|---|---|
| `base_rotate` | 1 | `b` | `base` | 11 |
| `shoulder_rotate` | 2 | `s` | `shoulder` | 12 + 13 (mirrored pair) |
| `elbow_rotate` | 3 | `e` | `elbow` | 14 |
| `elbow_roll` (custom) | 7 | `er` | `elbowRoll` | 18 (labelled "#6" on the servo) |
| `wrist_rotate` | 4 | `t` | `wrist` | 15 |
| `wrist_roll` | 5 | `r` | `roll` | 16 |
| `gripper` | 6 | `g` | `hand` | 17 |

Elbow roll: + is the right-hand rule about the elbow-to-wrist axis; limits +/-pi (cable wrap is
the only mechanical limit).

Elbow: -pi/2 to pi (stock firmware: 0 to pi). Since 2026-12-22 the firmware puts elbow 0 at servo step 1636
(`ARM_ELBOW_ZERO_POS` in `RoArm-M3_config.h`, stock 1024), so -pi/2 is step 612 rather than the 0/4095 wrap.
The elbow servo (14) was recalibrated to suit: its plain calibration (2048) with the elbow at 36.2 deg, which
put straight at 1636. Firmware with the stock zero would put every elbow angle about 36 deg off. A `T:213` on the
elbow keeps the zero; shifting the calibration by a few hundred steps with `T:213` failed (ok false) on this servo.

## Firmware

Build tools (no sudo needed): `arduino-cli` in `~/.local/bin`, ESP32 core **3.0.7** (matches
Waveshare's ESP-IDF 5.1.4 build), libraries: SCServo 1.0.2, **INA219_WE 1.3.8** (1.4 renamed its
constants), ArduinoJson 7, Adafruit SSD1306/GFX/BusIO, ESP Async WebServer, **Async TCP**.

```bash
cd firmware/RoArm-M3_custom
~/.local/bin/arduino-cli compile -b esp32:esp32:esp32:PartitionScheme=default --output-dir build .
# stop anything using the port first; flashing reboots the arm to its power-on pose
~/.local/bin/arduino-cli upload  -p /dev/ttyUSB0 -b esp32:esp32:esp32:PartitionScheme=default --input-dir build .
```

The app uses 99% of its 1280 KB partition (about 11 KB free).

Custom serial commands added to Waveshare's JSON protocol:

| Command | Meaning |
|---|---|
| `{"T":101,"joint":7,...}`, `"elbowRoll"` in `T:102`, `"er"` in `T:122` | elbow roll; absent = hold |
| `{"T":211,"id":N,"cmd":0/1}` | torque off/on for one servo, no movement (on = hold where it is) |
| `{"T":212,"id":N}` | set one servo's current position as its middle, leave torque off |
| `{"T":213,"joint":N,"rad":r}` | calibrate a joint so its current position reads `r` (firmware angle) |
| `{"T":214,"id":N,"addr":A[,"value":V]}` | read/write servo registers 21/22/23 (P/D/I) and 26/27 (dead band) |
| `{"T":215,...}` (fields as `T:102`) | streaming joint command: latest wins (single slot, not the queue), so a stream can't back up |
| `{"T":216}` | streaming counters: `{"T":216,"rx":N,"applied":N,"dropped":N}` |

Other firmware changes: feedback streams continuously (`InfoPrint = 2`); base, shoulder and elbow
boot with servo gains P=16 **I=4** (removes gravity sag; on the base, a 2.6 deg friction error).

Homing (power-on and `{"T":100}`): every servo first holds where it is; then the elbow goes to 0
(forearm straight in line with the upper arm); then shoulder and base to 0; then elbow roll, wrist
and wrist roll to 0. The gripper stays where it is (2026-12-22): the ROS driver homes it by stalling,
see "Gripper homing". The arm ends pointing straight up. If a base, shoulder
or elbow servo doesn't answer or arrive within 10 s, homing stops and the arm holds where it is
(message on serial). Homing no longer re-zeroes shoulder servo 13 (the stock firmware did, every
time), so the stored shoulder calibration is what counts; if the two shoulder servos disagree by
more than 40 steps it refuses to home until the shoulder is calibrated (`T:213`).

Serial: **921600 baud** (since 2026-12-11; was 115200). Feedback streams at about 59 Hz.

Opening the serial port resets the ESP32 and the arm drives to its power-on pose.

To restore the previous custom firmware (full flash write, wipes the current firmware):
`esptool --port /dev/ttyUSB0 write_flash 0 firmware/backup/roarm_m3_custom_backup_2026-12-11.bin`
(esptool comes with the ESP32 core: `PYTHONPATH=~/.arduino15/packages/esp32/tools/esptool_py/4.6 python3 -m esptool ...`).

## Settings stored in the servos (not in any file here)

Set on 2026-12-11; they survive reflashing. Read them back with `/roarm/servo_register`.

- **Calibration (middle position):** base (11), shoulder (12, 13; corrected 4.3 deg) and elbow (14). Elbow (14) redone 2026-12-22 for the
  new elbow zero (see Joints).
  2026-12-19, after the elbow-roll rebuild and the end-effector quick release: elbow roll (18), wrist roll (16;
  corrected 8.1 deg) and the others rechecked; wrist (15) needed no change. Home pose checked on the arm.
- **Dead band 2 steps** (registers 26 and 27): elbow (14), shoulder (12, 13) and base (11, set 2026-12-13). Stops the
  integral term hunting across gear backlash. Other servos: 0.
- **Rail gripper servo ID 17** (2026-12-22; was 2), the same ID as the stock gripper, because the firmware
  hard-codes the gripper as 17. Only one tool is ever plugged in. A new tool's servo needs its ID set the
  same way: `{"T":501,"raw":<old>,"new":17}` with the other gripper unplugged. Middle position not yet calibrated:
  stall homing finds the exact zero, but the closed position should sit near servo step 2047 so the firmware's
  700-3396 step clamp leaves room to open (see "Gripper homing").

## ROS 2

### Build

Needs ROS 2 Jazzy (`setup/01_install_ros2_jazzy.sh`). Build on each machine that runs the arm or RViz:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y   # first time, or after a package.xml changes
colcon build --symlink-install
```

**Rebuild after every `git pull` that adds, renames or deletes files**, such as a new end effector,
mesh, xacro or launch file. `--symlink-install` links each file into `install/` one at a time, so
edits to existing files take effect without a rebuild, but new files are invisible until you rebuild.
The symptom is a launch error such as `File .../install/roarm_moveit_config/share/.../roarm_m3_custom.srdf.xacro doesn't exist`.
Changes to message or service definitions in `roarm_msgs` and changes to `setup.py` also need a rebuild.

If a build looks stale (for example, after removing files), do a clean build:

```bash
cd ros2_ws && rm -rf build install log && colcon build --symlink-install
```

### Quick start: `start_arm.sh`

```bash
./start_arm.sh               # Jetson: driver, robot_state_publisher, foxglove_bridge and MoveIt; moves enabled
./start_arm.sh --read-only   # same, but the driver refuses every move
./start_arm.sh rviz          # PC (WSL), in its clone of this repo: RViz with the MotionPlanning panel
./start_arm.sh --tool=rail_gripper        # with the rail gripper on the quick release (default roarm_hand)
./start_arm.sh rviz --tool=rail_gripper   # RViz must be given the same tool
```

It asks before starting, because opening the serial port can make the arm home (`-y` skips the question),
then prints the address for Lichtblick. Ctrl-C stops everything it started; MoveIt takes about 5 s to exit.

### Starting the parts by hand

```bash
source ros2_ws/install/setup.bash          # after building (see Build)
ros2 launch roarm_driver roarm.launch.py                        # read-only
ros2 launch roarm_driver roarm.launch.py enable_commands:=true  # accept commands and services
ros2 launch roarm_driver roarm.launch.py model:=roarm_m3        # stock arm
ros2 launch roarm_driver roarm.launch.py end_effector:=rail_gripper   # the tool on the quick release
ros2 launch roarm_moveit_config move_group.launch.py end_effector:=rail_gripper   # same tool for MoveIt
```

The launch starts the driver, `robot_state_publisher` and `foxglove_bridge` (port 8765).

Topics: `/joint_states`, `/roarm/joint_table` (one row per joint, for a Table panel on
`/roarm/joint_table.joints`), `/roarm/feedback_raw`, and `/roarm/joint_command` (input:
`sensor_msgs/JointState`, absolute targets by joint name; joints not named hold).

Services (with `enable_commands:=true`): `/roarm/move_to`, `/roarm/set_torque`, `/roarm/calibrate`
(optional `angle`, `degrees`), `/roarm/set_gains` (until reboot), `/roarm/servo_register`.
Joint commands are refused while any joint is limp.

### Trajectories: `FollowJointTrajectory`

`/arm_controller/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`, needs
`ros-jazzy-control-msgs`) is the interface MoveIt and other ROS tools use. The driver splines the
trajectory through its waypoints (quintic with velocities and accelerations, cubic with
velocities, otherwise cubic with estimated velocities that don't overshoot), and streams it
exactly like `move_to`, with the same in-motion sag tracking and end-of-move corrections.

- Joints not in the trajectory hold. A first point at t=0 must be within 0.1 rad of the arm
  (`trajectory_start_tolerance`); the small difference is faded out over the whole trajectory
  (minimum-jerk), so the plan starts exactly where the arm is without a speed spike. A first point
  later than t=0 gets the arm's current position added at t=0.
- Refused with an error code: unknown joints, times not increasing, points outside joint limits,
  or speeds over the servo speed limit (about 0.78 rad/s at `stream_speed` 600).
- Path tolerances in the goal are checked while moving; goal tolerances (default 0.02 rad,
  `trajectory_goal_tolerance`) after the corrections.
- A new trajectory replaces a running one; cancelling brakes it to a stop; `move_to`,
  `joint_command`, `set_torque` or a reboot also stop it.

```bash
python3 ros2_ws/src/roarm_driver/tools/traj_test.py shoulder_rotate,elbow_rotate \
  1.0:0.12,1.40 2.0:0.25,1.22 4.0:0.0,1.5708
```

### Gripper: `GripperCommand`

`/gripper_controller/gripper_cmd` (`control_msgs/action/GripperCommand`, MoveIt's gripper
interface): `command.position` is the opening in rad (0 = closed, up to 1.5), moved smoothly like
`move_to`. `command.max_effort` > 0 sets the gripper servo's torque limit (1-1000, `T:107`; the
firmware boots with 300). Stopping more than `gripper_tolerance` (0.05 rad) short of the target,
e.g. on an object, is reported as `stalled` and still succeeds. To grip: close (position 0) with the
`max_effort` you want, then open to the tool's open position. Refused until the gripper is homed.

### Gripper homing (2026-12-22)

The tool's zero is found by stalling, not by the servo's stored middle position:

1. the gripper's torque limit is set to the tool's homing `torque` (150)
2. it closes at `speed` (0.3 rad/s) until it moves less than `stall_steps` (3) servo steps in `stall_time` (0.4 s)
3. that position becomes URDF 0 (closed) for this run of the driver; the gripper is told to stay there
4. the torque limit goes back to `run_torque` (300) and the gripper opens to the tool's `open` position

It runs when the driver starts with `enable_commands` (once feedback arrives) and on
`ros2 service call /roarm/home_gripper std_srvs/srv/Trigger`, e.g. after changing jaws. Until it has succeeded,
anything that moves the gripper is refused. It fails, and holds the gripper where it is, if the gripper
reaches the firmware's clamp (servo steps 700-3396) without stalling: the closing direction (`sign`) is wrong,
or the servo's middle position is far from closed. Calibrating the gripper (`/roarm/calibrate`) needs a new homing.

The settings are per tool, under `end_effectors` in `roarm_driver/config/roarm_m3_custom.yaml`, chosen by
the `end_effector` launch argument. `gripper` there replaces the gripper joint's `sign`, `min` and `max`.
The firmware no longer moves the gripper at power-on, in homing (`T:100`) or with all torque off (`T:210`).

### MoveIt: `roarm_moveit_config`

Installed with `ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners-ompl
ros-jazzy-moveit-kinematics ros-jazzy-moveit-simple-controller-manager ros-jazzy-moveit-configs-utils
ros-jazzy-moveit-ros-planning-interface ros-jazzy-moveit-py ros-jazzy-pick-ik` (no RViz on the Jetson).

- Groups: `arm` (base_link to hand_link, six joints including the elbow roll) and `gripper`.
  Named poses: `home` (upper arm vertical, forearm horizontal; not the power-on pose, which has the elbow at 0), `open`, `closed`. IK: `pick_ik`. Planner: OMPL RRTConnect.
- Speed limits (`config/joint_limits.yaml`) are 0.7 rad/s, scaled by 0.5 by default, under the
  driver's servo limit. Execution goes to the driver's two actions (`config/moveit_controllers.yaml`).
- Collision meshes are simplified hulls (see `meshes/roarm_m3_custom/collision`). `move_pose.py` also checks every
  point of a plan against a floor height.
- The URDF joint limits are the driver's joint-map limits (the real arm's).

```bash
ros2 run roarm_moveit_config move_pose.py --where                 # hand pose now
ros2 run roarm_moveit_config move_pose.py 0.22 0.05 0.30          # hand to x y z (m), least posture change
ros2 run roarm_moveit_config move_pose.py 0.25 0 0.20 0 90 0 --deg # position + roll pitch yaw
ros2 run roarm_moveit_config move_pose.py --named home
ros2 run roarm_moveit_config move_pose.py --gripper open           # or closed, or an opening in rad
#   --plan-only  plan and report without moving;  --speed 0.05-1.0;  --floor M (default 0.01)
ros2 launch roarm_moveit_config move_group.launch.py               # move_group, for RViz on another machine
```

`move_pose.py` targets `hand_link`'s origin (on the wrist-roll axis); the fingertips are about
0.12 m further along the hand. For an x y z goal it solves the joints itself from the current
posture (weighted damped least squares, elbow and wrist roll discouraged), so the arm makes the
smallest move; a full pose goes through `pick_ik`, seeded from the current posture. Heights are
from the bottom of the base.

### Smooth moves: `/roarm/move_to`

```bash
ros2 service call /roarm/move_to roarm_msgs/srv/MoveTo \
  "{joints: [shoulder_rotate, elbow_rotate], positions: [0.25, 1.22], duration: 2.0}"
ros2 topic echo /roarm/move_state     # moving / correcting N / done (with errors) / stopped
```

The driver plans a minimum-jerk path (all joints start and finish together, zero speed and
acceleration at both ends) and streams it to the arm at 40 Hz as `T:215` commands (`stream_command:=102` for firmware
older than 2026-12-11). `move_state` "done" includes the firmware's counts of stream commands
received, applied and dropped during the move. When the move ends it measures
each joint's error and makes up to two short correction moves for gravity sag (not on the
gripper). Errors inside the joints' friction band (about 0.6-1 deg at servo P=16, about 0.3 deg at P=32) don't respond
to corrections; scaling corrections up (`correction_boost`) made joints jump past the target, so
it is off by default. Until the driver has
commanded a joint, it assumes the servo is still aiming at its power-on angle (`init` in the joint
map) if the joint is within 0.07 rad of it, so the first move doesn't add the sag again. `duration: 0` picks a gentle duration from `max_joint_speed` (0.5 rad/s peak).

Speed limits for `move_to` are per joint, `max_speed` in the joint map (peak rad/s): wrist roll, elbow
roll and gripper 2.0, wrist 1.0, base, shoulder and elbow 0.5. Peak speed is 1.875 x distance /
duration, so 2 rad on the wrist roll takes at least 1.9 s. A shorter `duration` is lengthened, and
the reply says so and names the joint. Trajectories (MoveIt) keep their 0.78 rad/s limit, and the
gripper action and corrections stay at `max_joint_speed`.

The wrist roll has `track: false` in the joint map, which turns the in-motion correction below off for
it. At speed the servo lags the plan by far more than `track_delay` (about 25 deg at 2 rad/s), and the
correction took that for sag: 3.1 deg overshoot on a 2 rad, 2.5 s move. Without it: no overshoot and
0.26 deg final error, down to 2 s (2026-12-13). The elbow roll and wrist have not been tested at their limits.

In-motion correction (`track_gain`, 1/s, default **6**, 0 = off; can be changed while running with
`ros2 param set /roarm_driver track_gain 0.0`): while the plan moves a joint, the driver compares
the arm with where the plan was `track_delay` (0.05 s) ago and adds `track_gain` x error x dt to
that joint's command offset, weighted by the planned speed so it fades out near standstill
(static friction would make it hunt). The offset is then held, and carried into the next move as
its starting estimate. This takes the sag out during the move instead of with a separate
correction afterwards: on the arm (2026-12-11) gain 6 built up the shoulder's 1.8 deg and the
elbow's 2 deg of sag correction during the move, which then arrived in one motion with no visible
correction, 0.26-0.29 deg from target. End-of-move corrections only run for errors over
`correct_tolerance` (4 steps, 0.35 deg, about the friction band at P=32). A new
`move_to`, a `/roarm/joint_command`, `set_torque` or `calibrate` stops a move in progress.
A cancel or a new move brakes it smoothly to rest over `stop_time` (0.3 s); `joint_command`,
`set_torque`, `calibrate`, a reboot or lost feedback stop it at once.

With commands enabled the driver sets the servo gains on the base, shoulder and elbow to **P=32, I=0**
(base tested 2026-12-13 with `move_to`: within 0.44 deg, no hunting)
at start and after every ESP32 reboot (RAM only; parameters `servo_p` and `servo_i`, launch
argument `servo_i:=-1` keeps the firmware's P=16 I=4). P=32 roughly halves gravity sag and the
friction band compared with the firmware's P=16: final errors 0.09-0.26 deg against 0.6-0.96 deg,
with no buzzing (tested 2026-12-11). The servos' integral term removes sag but makes the joints hop for 2-3 s after
every move; `move_to` corrects the sag itself. A consequence: plain `/roarm/joint_command` moves
now end up to about 4 deg short against gravity.

The joint map (`roarm_driver/config/roarm_m3_custom.yaml`) holds names, feedback/command keys,
sign/offset, limits, servo IDs and calibration poses. Add a joint there, not in code.

Tools in `roarm_driver/tools/`: `gain_sweep.py`, `step_test.py`, `hold_watch.py` (gain tuning),
`smooth_test.py` (step vs streamed moves, with lag analysis and plots),
`traj_test.py` (send a FollowJointTrajectory goal from waypoints on the command line),
`push_urdf.py` (update the running model without a restart).

### URDF

`roarm_m3_custom.urdf` is the owner's model (originally `~/git/roarm3.6/urdf/model.urdf`) with
mesh paths changed to `package://roarm_description/...` (spaces in mesh names replaced by
underscores; `foxglove_bridge` won't serve them otherwise) and one fix: the `elbow_roll` joint
origin is rotated -90 deg about Z. At an elbow-roll reading of 0 the real wrist hinge is at 90 deg
to the elbow hinge. This is the arm's correct zero (confirmed after the 2026-12-19 rebuild): keep it.

### End effectors (2026-12-22)

The custom arm is now `urdf/roarm_m3_custom.urdf.xacro`, with the tool on the quick release chosen by
the `end_effector` argument. Every launch file and `start_arm.sh` take it; the default is `roarm_hand`.
Changing tools means restarting the driver launch and move_group (and RViz) with the new name.

| `end_effector` | What | Files |
|---|---|---|
| `roarm_hand` | The stock RoArm hand and thumb, exactly as the old URDF had them | `urdf/end_effectors/roarm_hand.xacro` |
| `rail_gripper` | MGN7 rail gripper, ST3215-HS, `AK 450 Gripper v4` | `urdf/end_effectors/rail_gripper.xacro`, `meshes/.../Rail_Gripper_*.stl` |

- `hand_link` (the wrist-roll output) now has no geometry. Tools hang off `tool_flange`, the wrist
  servo horn's face (13.1 mm towards the wrist from `hand_link`), in the quick release's coordinates.
  The quick release's robot side is in the wrist mesh.
- Every tool has a joint called `gripper`, so the SRDF's `gripper` group, `moveit_controllers.yaml` and
  the driver's joint map work for either. For the rail gripper it's the pinion's angle: 0 closed
  (fingertips touching), 1.25 rad = 30 mm open, 12 mm of jaw travel per radian. The jaws are mimic
  joints of it (`rail_gripper_right_jaw`, `rail_gripper_left_jaw`). Its zero comes from stall homing;
  it closes as the servo angle falls (`sign: 1.0` under `end_effectors.rail_gripper`, found on the arm 2026-12-22).
- The SRDF is `config/roarm_m3_custom.srdf.xacro` with each tool's poses and collision pairs in
  `config/end_effectors/<tool>.srdf.xacro`. The rail gripper's pairs came from `collisions_updater`
  (60000 states). Rerunning it for `roarm_hand` gave the same pairs as before.
- The rail gripper meshes are the Alibre assembly with the jaws closed, the body at the bottom of its
  spring travel. Collision meshes are convex hulls of each part.
- To add a tool: a new `urdf/end_effectors/<name>.xacro` defining the macro `end_effector` (links off
  `tool_flange` and a `gripper` joint), a `config/end_effectors/<name>.srdf.xacro` defining
  `end_effector_states` and `end_effector_collisions`, and an entry under `end_effectors` in
  `roarm_driver/config/roarm_m3_custom.yaml` (gripper limits and homing). Its servo must be ID 17.
- `roarm_m3_custom.urdf` and `roarm_m3_custom.srdf` are kept but no longer used by the launch files.
- `push_urdf.py` needs a plain URDF: `xacro roarm_m3_custom.urdf.xacro end_effector:=rail_gripper > /tmp/arm.urdf`.

### HID controller: `roarm_teleop` (2026-12-22)

The FranksWorkshop controller (USB `1c40:04d9`, `/dev/input/js0`): two sprung 3-axis sticks with a button on
top, a slider, 3 push buttons with LEDs, a toggle switch, an LED and an e-stop. Start it with
`./start_arm.sh --teleop`, which also starts MoveIt Servo for Cartesian mode. Settings:
`roarm_driver/config/teleop.yaml`.

- **Each stick moves the arm only while the button on its top is held.** Let go and its joints brake.
  Unplugging the controller or stopping the node stops the arm too.
- **Joint mode** (the default), speed proportional to deflection: left stick left/right = base, up/down =
  shoulder, twist = elbow; right stick twist = elbow roll, up/down = wrist, left/right = wrist roll.
- **Cartesian mode** (MoveIt Servo): the left stick moves the hand in the base frame (up/down = forward/back,
  left/right, twist = up/down); the right stick turns it about its own axes (twist = roll about the tool
  axis, up/down = pitch about the wrist hinge, left/right = the third axis). It turns about `hand_link` (the
  wrist-roll output), not the fingertips. Cartesian mode doesn't work with the wrist straight (wrist 0, as in
  the home pose): there the elbow-roll and wrist-roll axes line up and Servo stops. Bend the wrist in joint mode first.
- **Push buttons** (the three on the left, top to bottom): **Home** moves to the home pose (only while a
  stick button is held; its LED stays lit until the move ends); **Joint** selects joint mode (the start-up
  mode); **World** selects Cartesian mode. The selected mode's button is lit.
- **Toggle switch** = speed: off slow (25%), on fast. The controller gives it the same HID usage as the Joint
  button, so the kernel drops it: `roarm_teleop` reads it from the raw HID report (bit 76). The e-stop sends
  nothing (it should cut servo power in hardware).
- **Bicolour LED:** red while teleop runs but the driver isn't up, green when it is (joint states arriving and
  `move_to` available); off when teleop stops. LEDs and the toggle switch need write access to the
  controller's hidraw node: `setup/99-franksworkshop-hid.rules`. The descriptor names each control (USB
  string descriptors: JointLED, WorldLED, HomeLED, MachineOn, GripperTip and so on).
- **Slider = gripper,** once it has been moved after start-up: at the bottom it opens to the tool's open
  position; above 25% it closes, with the torque limit rising from 50 to 1000 at the top.
- Directions (`sign` in `teleop.yaml`) are not yet checked on the arm.
- The node reads the device directly (not `joy_node`), so axis and button numbers are the kernel's. It
  publishes `/joy` for recording and `/roarm/teleop_state`.
- Driver side, `/roarm/jog` (`sensor_msgs/JointState`, speeds in `velocity`): streamed like `move_to`. Speed
  changes are limited to `jog_accel` (2 rad/s²), scaling all joints together so a Cartesian jog stays on its
  line. Each joint is capped at its `max_speed`, stopped at joint limits, and braked to a stop when messages stop for
  `jog_timeout` (0.2 s). Refused while joints are limp or the gripper is homing. Anything else that moves the arm takes over.
- Servo (`roarm_moveit_config/config/servo.yaml`, `launch/servo.launch.py`) takes twists on
  `/servo_node/delta_twist_cmds` and outputs joint speeds on `/roarm/servo_velocities`, which `roarm_teleop`
  forwards to `/roarm/jog`; Servo moves nothing itself. It uses the KDL IK solver: with `move_group`'s pick_ik
  (1 mm tolerance) jogs curved off their line, and Servo has no IK-free mode. Its singularity thresholds are
  50 and 100, not the defaults 17 and 30: this arm is small, so its ordinary poses already score 22-38.

### Lichtblick / Foxglove

Connect to `ws://<jetson-ip>:8765`. In the 3D panel set **Scene > Mesh up axis = Z-up** (the
default Y-up lays every STL on its side), and add the model as a URDF custom layer from the
`/robot_description` topic.
