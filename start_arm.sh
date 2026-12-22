#!/usr/bin/env bash
# Start everything needed to run the RoArm-M3 from Lichtblick and RViz.
#
#   ./start_arm.sh               on the Jetson: driver, robot_state_publisher, foxglove_bridge, MoveIt move_group
#   ./start_arm.sh --read-only   same, but the driver refuses every move
#   ./start_arm.sh -y            don't ask before starting (starting can make the arm home)
#   ./start_arm.sh rviz          on the PC (WSL): RViz with the MotionPlanning panel
#   --tool=NAME                  the tool on the quick release: roarm_hand (default) or rail_gripper.
#                                Give the same one on the Jetson and for rviz.
#   --teleop                     also start roarm_teleop (the HID controller) and MoveIt Servo (its Cartesian mode)
#
# Ctrl-C stops everything it started. PORT=/dev/... overrides the serial port.
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PORT="${PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_4e27631a427fef11ae151c1cedd322a4-if00-port0}"
BRIDGE_PORT=8765
FEEDBACK_TIMEOUT=60

die() { echo "ERROR: $*" >&2; exit 1; }
usage() { sed -n '2,12s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; }

mode=arm; commands=true; ask=true; tool=roarm_hand; teleop=false
for a in "$@"; do
  case "$a" in
    rviz) mode=rviz ;;
    --read-only) commands=false ;;
    -y|--yes) ask=false ;;
    --tool=*) tool="${a#--tool=}" ;;
    --teleop) teleop=true ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; die "unknown option: $a" ;;
  esac
done

[ -f "$HERE/ros2_ws/src/roarm_description/urdf/end_effectors/$tool.xacro" ] ||
  die "unknown tool: $tool (see ros2_ws/src/roarm_description/urdf/end_effectors)"
[ -f /opt/ros/jazzy/setup.bash ] || die "ROS 2 Jazzy is not installed (/opt/ros/jazzy)"
[ -f "$HERE/ros2_ws/install/setup.bash" ] ||
  die "workspace not built: cd $HERE/ros2_ws && colcon build --symlink-install"
source /opt/ros/jazzy/setup.bash
source "$HERE/ros2_ws/install/setup.bash"
set -u

if [ "$mode" = rviz ]; then
  command -v rviz2 >/dev/null ||
    die "rviz2 is not installed here. Run this on the PC (WSL), not on the Jetson."
  [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] || die "no display: run this from a desktop session or WSL"
  echo "Looking for move_group on the network..."
  timeout 20 ros2 node list --no-daemon --spin-time 5 2>/dev/null | grep -qx /move_group ||
    echo "WARNING: /move_group not found. Start ./start_arm.sh on the Jetson first; under WSL, check mirrored networking." >&2
  exec ros2 launch roarm_moveit_config rviz.launch.py end_effector:="$tool"
fi

[ -e "$PORT" ] || die "serial port not found: $PORT (is the arm plugged in and powered?)"
[ -r "$PORT" ] && [ -w "$PORT" ] || die "no access to $PORT (is this user in the dialout group?)"
# A second program on the port would corrupt the serial traffic to the arm.
if command -v fuser >/dev/null && fuser -s "$(readlink -f "$PORT")" 2>/dev/null; then
  die "$PORT is already in use; is the driver already running?"
fi
[ -z "$(ss -Hltn "sport = :$BRIDGE_PORT")" ] ||
  die "port $BRIDGE_PORT is already in use; is foxglove_bridge already running?"

if $ask; then
  echo "Starting opens the serial port, which can restart the arm's controller. The arm then homes:"
  echo "it moves until it points STRAIGHT UP, even with --read-only. Clear the space around it."
  read -r -p "Start now? [y/N] " reply || reply=
  [[ "$reply" =~ ^[Yy]$ ]] || { echo "Not started."; exit 1; }
fi

pids=()
# Run in the background in its own process group: Ctrl-C goes to this script, and stop() passes it on once.
start() { set -m; "$@" & pids+=("$!"); set +m; }
stop() {
  trap '' INT TERM HUP
  trap - EXIT
  local p i
  [ ${#pids[@]} -gt 0 ] && echo "Stopping..."
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done   # launch and its nodes, as a terminal would
  for i in $(seq 100); do
    [ -z "$(jobs -pr)" ] && break
    sleep 0.1
  done
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done   # anything left after 10 s
}
trap stop EXIT
trap 'exit 130' INT
trap 'exit 143' TERM HUP

start ros2 launch roarm_driver roarm.launch.py port:="$PORT" enable_commands:=$commands end_effector:="$tool" teleop:=$teleop
driver=${pids[0]}

echo "Waiting for joint feedback from the arm..."
SECONDS=0
until timeout 5 ros2 topic echo --once --no-daemon /joint_states sensor_msgs/msg/JointState >/dev/null 2>&1; do
  kill -0 "$driver" 2>/dev/null || die "the driver launch stopped; see the messages above"
  [ $SECONDS -lt $FEEDBACK_TIMEOUT ] || die "no joint feedback after $FEEDBACK_TIMEOUT s; is the arm powered?"
done

start ros2 launch roarm_moveit_config move_group.launch.py end_effector:="$tool"
SECONDS=0
until timeout 10 ros2 node list --no-daemon --spin-time 2 2>/dev/null | grep -qx /move_group; do
  [ "$(jobs -pr | wc -l)" -eq ${#pids[@]} ] || die "a launch stopped; see the messages above"
  [ $SECONDS -lt 60 ] || die "move_group did not start within 60 s"
done
$teleop && start ros2 launch roarm_moveit_config servo.launch.py end_effector:="$tool"   # Cartesian mode

echo
echo "=================================================================="
if $commands; then echo " Running. Moves are ENABLED: wait until the arm is still before the first one."
else echo " Running READ-ONLY: planning works, moves are refused."; fi
echo " Tool: $tool"
$teleop && echo " Teleop: hold a stick's top button to move with it; Joint / World buttons pick the mode, toggle switch = fast"
echo " Lichtblick: open a Foxglove WebSocket connection to"
ip -4 -o addr show scope global up | awk -v p=$BRIDGE_PORT \
  '$2 !~ /^(docker|br-|veth|l4tbr|usb)/ {sub("/.*","",$4); printf "     ws://%s:%s   (%s)\n", $4, p, $2}'
echo " RViz: on the PC (WSL), in its clone of this repo:  ./start_arm.sh rviz"
echo " Ctrl-C here stops everything."
echo "=================================================================="

wait -n "${pids[@]}"
die "a launch stopped unexpectedly; stopping the rest"
