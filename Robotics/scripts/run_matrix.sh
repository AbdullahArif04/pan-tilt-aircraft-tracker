#!/usr/bin/env bash
# Test matrix: flight type x noise (m) x method (pid_only, ai). One test flight per type.
# Logs: ~/pointing_logs/<method>_<type>_s<noise>.csv.  Needs: colcon build done, ~/ai_predictor.pt present.
#   bash Robotics/scripts/run_matrix.sh
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$HERE/../.."
source /opt/ros/jazzy/setup.bash
source "$ROOT/Robotics/ros2_ws/install/setup.bash"
TEST="$ROOT/Robotics/flights/trajectories/test"
LOGS=$HOME/pointing_logs/run_logs
mkdir -p "$LOGS"
MODEL=$HOME/ai_predictor.pt

for kind in straight turn climb waypoint random; do
  f=$(ls "$TEST"/traj_${kind}_*.csv | head -1)
  secs=$(( $(wc -l < "$f") / 10 + 5 ))
  for sigma in 2.0 10.0 25.0; do
    for method in pid_only ai; do
      name="${kind}_s${sigma}"
      PRED=""; stub=true
      if [ "$method" = ai ]; then
        ros2 run predictors ai_predictor --ros-args -p model_path:="$MODEL" > "$LOGS/predictor_${name}.log" 2>&1 & PRED=$!
        sleep 4; stub=false
      fi
      echo "== $method $name ($secs s)"
      timeout -s INT "$secs" ros2 launch pan_tilt_bringup system.launch.py \
        flight_file:="$f" flight:="$name" method:="$method" noise_sigma_m:="$sigma" \
        use_stub_predictor:="$stub" > "$LOGS/${method}_${name}.log" 2>&1 || true
      if [ -n "$PRED" ]; then kill "$PRED" 2>/dev/null || true; pkill -f "predictors/lib/predictors/ai_predictor" 2>/dev/null || true; wait "$PRED" 2>/dev/null || true; fi
      sleep 2
    done
  done
done
echo "MATRIX DONE"
