#!/usr/bin/env bash
# Sprint 1 robotics demo. Needs Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (Robotics/scripts/install_ros_jazzy.sh).
#
#   bash "Robotics/sprint1_demo/run_demo.sh"                    # head follows the aircraft automatically
#   bash "Robotics/sprint1_demo/run_demo.sh" turn_01            # pick another flight (see Robotics/flights/trajectories/)
#   TRACK=false bash "Robotics/sprint1_demo/run_demo.sh"        # head stays still; drive it with run_keyboard.sh
#   GUI=false  bash "Robotics/sprint1_demo/run_demo.sh"         # RViz only (no Gazebo window)
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
FLIGHT="${1:-waypoint_01}"
FILE="$REPO/Robotics/flights/trajectories/traj_${FLIGHT}.csv"
[ -f "$FILE" ] || { echo "No such flight: $FILE"; ls "$REPO/Robotics/flights/trajectories" | grep '^traj_' ; exit 1; }

source /opt/ros/jazzy/setup.bash
WS="$HOME/sprint1_ws"
mkdir -p "$WS" && cd "$WS"
colcon build --symlink-install --base-paths \
  "$REPO/Robotics/pan_tilt_description" "$REPO/Robotics/pan_tilt_teleop" \
  "$REPO/Robotics/ros2_ws/src/aircraft_sim" "$HERE" 2>&1 | tail -5
source "$WS/install/setup.bash"

echo "Flight: $FILE"
exec ros2 launch sprint1_demo sprint1.launch.py flight_file:="$FILE" \
  track:="${TRACK:-true}" gui:="${GUI:-true}"
