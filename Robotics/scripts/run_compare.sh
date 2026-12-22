#!/usr/bin/env bash
# AI and Kalman at the same time, on the same flight and the same noisy radar points (Jasim).
# Opens Gazebo (camera behind the head), RViz (scene + labels) and the "Compare view (AI vs Kalman)" window: error over time, accuracy
# (predictions within 20 m of the real path) and average error of the raw radar, the AI and the Kalman filter.
#   bash Robotics/scripts/run_compare.sh [flight] [ai|kalman] [launch options]
#     flight: turn_001, extreme_001, near_001 ... or manual (fly it yourself with the "Aircraft control" panel)
#     second word: which predictor drives the head (default ai); the other runs alongside, the scores are the same
#   bash Robotics/scripts/run_compare.sh turn_001
#   bash Robotics/scripts/run_compare.sh turn_001 kalman gui:=false          # compare window only, lighter
#   bash Robotics/scripts/run_compare.sh turn_001 ai show_rviz:=false     # lighter: Gazebo + compare window
#   bash Robotics/scripts/run_compare.sh manual                           # you fly, both predictors are scored
# Needs the same builds as run_ai_demo.sh and the model ~/ai_predictor.pt (MODEL=<path>). Ctrl+C stops everything.
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
FLIGHT="${1:-turn_001}"; DRIVE="${2:-ai}"
MODEL="${MODEL:-$HOME/ai_predictor.pt}"
case "$DRIVE" in ai|kalman) ;; *) echo "second word must be ai or kalman (got: $DRIVE)"; exit 1;; esac
if [ "$FLIGHT" = manual ]; then FILE=manual
else
  FILE="$ROOT/Robotics/flights/trajectories/test/traj_${FLIGHT}.csv"
  [ -f "$FILE" ] || { echo "flight not found: $FILE (run: python3 Robotics/flights/make_flights.py --batch)"; exit 1; }
fi
[ -f "$MODEL" ] || { echo "model not found: $MODEL (put ai_predictor.pt there)"; exit 1; }

source /opt/ros/jazzy/setup.bash
source "$HOME/sprint1_ws/install/setup.bash"
source "$ROOT/Robotics/ros2_ws/install/setup.bash"

stop_all() {
  ps -eo pid,args | awk '/parameter_bridge|static_transform|robot_state_publisher|spawner|ros_gz|replay_node|ai_predictor|kalman_predictor|stub_predictor|predictive_tracker|demo_readout|chase_camera|scene_labels|smooth_aircraft_relay|aircraft_control|presentation_view|compare_view|trails_view|scope_view|live_plot|rviz2|gz_aircraft_relay|gz sim|ros2 launch/ && !/awk|run_compare/ {print $1}' \
    | xargs -r kill 2>/dev/null
}
# leftovers from an earlier run would publish a second aircraft, so clear them first
stop_all; sleep 3

echo "flight: $FILE"
echo "head driven by: $DRIVE   (the other predictor runs alongside)"
trap 'stop_all; exit 0' INT TERM
shift 2 2>/dev/null || shift $# 2>/dev/null
# steering lead that fits the model: 0.3 s for the old single-lead model, 0.1 s for the new path model
STEER_LEAD=0.1
if [ -f "$MODEL" ]; then STEER_LEAD="$(cd "$ROOT/Robotics/ros2_ws/src/predictors" && python3 -m predictors.ai_model --lead --want 0.1 "$MODEL" 2>/dev/null || echo 0.3)"; fi
echo "steering lead: $STEER_LEAD s"
ros2 launch predictors compare_demo.launch.py flight_file:="$FILE" model_path:="$MODEL" steer_lead_s:="$STEER_LEAD" drive:="$DRIVE" "$@" 2>&1 \
  | tee "$HOME/compare_run.log" | grep --line-buffered -E "NOW|COMPARE|ERROR|Traceback"
stop_all
