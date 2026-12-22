#!/usr/bin/env bash
# End-to-end check of the whole chain with the stand-ins (no Gazebo). Run on Ubuntu 24.04 with ROS 2 Jazzy:
#   bash Robotics/scripts/smoke_test.sh
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$HERE/../ros2_ws"
colcon build --packages-select pan_tilt_bringup
source install/setup.bash
OUT="$(mktemp -d)"
timeout -s INT 25 ros2 launch pan_tilt_bringup system.launch.py \
  out_dir:="$OUT" flight:=smoke \
  flight_file:="$HERE/../../Robotics/flights/trajectories/traj_turn_00.csv" || true
python3 "$HERE/check_log.py" "$OUT/pid_only_smoke.csv"
