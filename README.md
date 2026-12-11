# RoArm-M3 Pro (custom) on a Jetson Orin Nano

A Waveshare RoArm-M3 Pro, modified with an extra **elbow (forearm) roll** joint, controlled
from a Jetson Orin Nano (JetPack 7.2.1, Ubuntu 24.04) running ROS 2 Jazzy over USB serial.
Visualised in Lichtblick (or Foxglove) on a PC through `foxglove_bridge`.

## Layout

| Path | What |
|---|---|
| `setup/01_install_ros2_jazzy.sh` | Installs ROS 2 Jazzy ros-base, dev tools, rosdep, colcon, foxglove-bridge |
| `setup/02_read_feedback.py` | Stand-alone serial check: reads the arm's JSON feedback (sends only `{"T":105}`) |
| `firmware/RoArm-M3_custom/` | ESP32 firmware: Waveshare's 2026-07-01 release plus the custom changes (see its git history) |
| `firmware/backup/` | Full 4 MB flash image of the arm's *previous* custom firmware, with SHA-256 |
| `ros2_ws/src/roarm_description/` | URDF + meshes: `roarm_m3_custom.urdf` (this arm) and `roarm_m3.urdf` (stock M3) |
| `ros2_ws/src/roarm_driver/` | Serial driver node, joint maps, launch file, test tools |
| `ros2_ws/src/roarm_msgs/` | `JointTable` message and the driver's services |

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

Other firmware changes: feedback streams continuously (`InfoPrint = 2`); shoulder and elbow boot
with servo gains P=16 **I=4** (removes gravity sag).

Serial: **921600 baud** (since 2026-12-11; was 115200). Feedback streams at about 59 Hz.

Opening the serial port resets the ESP32 and the arm drives to its power-on pose.

To restore the previous custom firmware (full flash write, wipes the current firmware):
`esptool --port /dev/ttyUSB0 write_flash 0 firmware/backup/roarm_m3_custom_backup_2026-12-11.bin`
(esptool comes with the ESP32 core: `PYTHONPATH=~/.arduino15/packages/esp32/tools/esptool_py/4.6 python3 -m esptool ...`).

## Settings stored in the servos (not in any file here)

Set on 2026-12-11; they survive reflashing. Read them back with `/roarm/servo_register`.

- **Calibration (middle position):** base (11), shoulder (12, 13; corrected 4.3 deg) and elbow (14).
- **Dead band 2 steps** (registers 26 and 27): elbow (14) and shoulder (12, 13). Stops the
  integral term hunting across gear backlash. Other servos: 0.

## ROS 2

```bash
cd ros2_ws && colcon build --symlink-install
source ros2_ws/install/setup.bash
ros2 launch roarm_driver roarm.launch.py                        # read-only
ros2 launch roarm_driver roarm.launch.py enable_commands:=true  # accept commands and services
ros2 launch roarm_driver roarm.launch.py model:=roarm_m3        # stock arm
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
  (`trajectory_start_tolerance`); otherwise the arm's current position is used as the start.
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
map) if the joint is within 0.07 rad of it, so the first move doesn't add the sag again. `duration: 0` picks a duration from `max_joint_speed` (0.5 rad/s peak).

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

Start kick (`start_kick`, servo steps, default 0 = off, settable while running): at the start
of a move each moving joint's command is pushed that many steps ahead in its direction of
motion, then faded back out within `start_kick_time` (0.5 s), so the joint breaks static
friction as the plan starts instead of about 0.4 s later.

With commands enabled the driver sets the servo gains on the shoulder and elbow to **P=32, I=0**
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
to the elbow hinge.

### Lichtblick / Foxglove

Connect to `ws://<jetson-ip>:8765`. In the 3D panel set **Scene > Mesh up axis = Z-up** (the
default Y-up lays every STL on its side), and add the model as a URDF custom layer from the
`/robot_description` topic.
