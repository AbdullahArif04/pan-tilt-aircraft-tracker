#!/usr/bin/env bash
# Keyboard control of the head. Start run_demo.sh first (with TRACK=false), then run this in a second terminal.
#   A/D = pan left/right    W/S = tilt up/down    space = stop    +/- = speed    Q = quit
source /opt/ros/jazzy/setup.bash
source "$HOME/sprint1_ws/install/setup.bash"
exec ros2 run pan_tilt_teleop keyboard
