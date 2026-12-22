#!/usr/bin/env bash
# One command for the AI pointing demo (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic).
#   bash Robotics/scripts/run_ai_demo.sh [flight] [launch options]
#     flight: turn_001 (default), straight_001, climb_001, waypoint_001, random_001, extreme_001, near_001 ...
#             or manual: fly the aircraft yourself with the "Aircraft control" panel (speed, turn, climb sliders);
#             closing the panel ends the demo
#     launch options, to run fewer windows on a slow PC: gui:=false (no Gazebo window),
#       show_rviz:=false, head_view:=false (no RViz labels), chase:=false
#     head tuning: kp:=6.0 feed_forward:=true ff_tau_s:=0.3 steer_lead_s:=0.1 (see Robotics/scripts/head_sim.py)
# Same demo with the other predictors (Sprint 3 comparison), same window layout:
#   PREDICTOR=kalman bash Robotics/scripts/run_ai_demo.sh turn_001      # Marwa's Kalman filter (no model file needed)
#   PREDICTOR=none   bash Robotics/scripts/run_ai_demo.sh turn_001      # no predictor: the head aims at the raw measurement
#   (shortcuts: run_kalman_demo.sh, run_baseline_demo.sh)
# Live NOW / AHEAD graph: in a second terminal, ros2 run predictors live_plot
# Needs: the Sprint 1 demo built in ~/sprint1_ws (Robotics/sprint1_demo/run_demo.sh), this workspace built
#        (colcon build in Robotics/ros2_ws), and the trained model ~/ai_predictor.pt (or MODEL=<path>).
# Opens: Gazebo (third-person camera behind the head, aircraft at the top) and RViz (3D scene, labels, predicted path).
# Terminal prints NOW / AHEAD once a second. Ctrl+C stops everything.
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
FLIGHT="${1:-turn_001}"
MODEL="${MODEL:-$HOME/ai_predictor.pt}"
PREDICTOR="${PREDICTOR:-ai}"            # ai | kalman | none
case "$PREDICTOR" in ai|kalman|none) ;; *) echo "PREDICTOR must be ai, kalman or none (got: $PREDICTOR)"; exit 1;; esac
if [ "$FLIGHT" = manual ]; then FILE=manual
else
  FILE="$ROOT/Robotics/flights/trajectories/test/traj_${FLIGHT}.csv"
  [ -f "$FILE" ] || { echo "flight not found: $FILE"; exit 1; }
fi
if [ "$PREDICTOR" = ai ]; then [ -f "$MODEL" ] || { echo "model not found: $MODEL (put ai_predictor.pt there, or run with PREDICTOR=kalman)"; exit 1; }; fi

source /opt/ros/jazzy/setup.bash
source "$HOME/sprint1_ws/install/setup.bash"
source "$ROOT/Robotics/ros2_ws/install/setup.bash"

stop_all() {
  ps -eo pid,args | awk '/parameter_bridge|static_transform|robot_state_publisher|spawner|ros_gz|replay_node|ai_predictor|kalman_predictor|stub_predictor|predictive_tracker|demo_readout|chase_camera|scene_labels|smooth_aircraft_relay|aircraft_control|presentation_view|compare_view|trails_view|scope_view|live_plot|rviz2|gz_aircraft_relay|gz sim|ros2 launch/ && !/awk|run_ai_demo/ {print $1}' \
    | xargs -r kill 2>/dev/null
}
# leftovers from an earlier run would publish a second aircraft, so clear them first
stop_all; sleep 3

echo "flight: $FILE"
echo "predictor: $PREDICTOR"
[ "$PREDICTOR" = ai ] && echo "model:  $MODEL"
trap 'stop_all; exit 0' INT TERM
shift
# steering lead that fits the model: 0.3 s for the old single-lead model, 0.1 s for the new path model
STEER_LEAD=0.1
if [ "$PREDICTOR" = ai ] && [ -f "$MODEL" ]; then STEER_LEAD="$(cd "$ROOT/Robotics/ros2_ws/src/predictors" && python3 -m predictors.ai_model --lead --want 0.1 "$MODEL" 2>/dev/null || echo 0.3)"; fi
echo "steering lead: $STEER_LEAD s"
ros2 launch predictors ai_demo.launch.py flight_file:="$FILE" model_path:="$MODEL" steer_lead_s:="$STEER_LEAD" predictor:="$PREDICTOR" "$@" 2>&1 | tee "$HOME/ai_demo_run.log" \
  | grep --line-buffered -E "NOW|ERROR|Traceback"
stop_all
