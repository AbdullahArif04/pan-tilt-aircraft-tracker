#!/usr/bin/env bash
# Lag test: head lag (lag_tau) 0.3 s and 0.5 s vs the default 0.15 s already in ~/pointing_logs.
# 3 flight types x 2 methods x 2 lags, 10 m noise. Logs: ~/pointing_logs/lag/<method>_tau<tau>_<type>.csv
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$HERE/../.."
source /opt/ros/jazzy/setup.bash
source "$ROOT/Robotics/ros2_ws/install/setup.bash"
TEST="$ROOT/Robotics/flights/trajectories/test"
MODEL=$HOME/ai_predictor.pt
OUT=$HOME/pointing_logs/lag
LOGS=$OUT/run_logs
mkdir -p "$LOGS"

for tau in 0.3 0.5; do
  for kind in straight turn random; do
    f=$(ls "$TEST"/traj_${kind}_*.csv | head -1)
    secs=$(( $(wc -l < "$f") / 10 + 5 ))
    for method in pid_only ai; do
      name="tau${tau}_${kind}"
      PRED=""; stub=true
      if [ "$method" = ai ]; then
        ros2 run predictors ai_predictor --ros-args -p model_path:="$MODEL" > "$LOGS/predictor_${name}.log" 2>&1 & PRED=$!
        sleep 4; stub=false
      fi
      echo "== $method $name ($secs s)"
      timeout -s INT "$secs" ros2 launch pan_tilt_bringup system.launch.py \
        flight_file:="$f" flight:="$name" method:="$method" noise_sigma_m:=10.0 out_dir:="$OUT" \
        lag_tau:="$tau" use_stub_predictor:="$stub" > "$LOGS/${method}_${name}.log" 2>&1 || true
      if [ -n "$PRED" ]; then kill "$PRED" 2>/dev/null || true; pkill -f "predictors/lib/predictors/ai_predictor" 2>/dev/null || true; wait "$PRED" 2>/dev/null || true; fi
      sleep 2
    done
  done
done
echo "LAG TEST DONE"
