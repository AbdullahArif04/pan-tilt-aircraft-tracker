#!/usr/bin/env bash
# Sprint 3 accuracy test on the live ROS 2 system (stand-in chain, no Gazebo): 5 flight types x 3 methods.
# Methods: pid_only (no predictor), kalman (Marwa), ai (Jasim; skipped if there is no model file).
#   bash Robotics/scripts/run_final_tests.sh                    # head lag 0.3 s, 10 m noise, 90 s per run, about 25 minutes
#   LAG=0.5 SECS=60 NOISE=25 bash Robotics/scripts/run_final_tests.sh
#   MODEL=/path/ai_predictor.pt   (default ~/ai_predictor.pt)
# Needs: ROS 2 Jazzy, `colcon build` done in Robotics/ros2_ws (and sourced install), the test flights
#   (python3 Robotics/flights/make_flights.py --batch). Writes ~/pointing_logs/final/<method>_<type>.csv and the
#   table Robotics/results/live_final_lag<LAG>.md. Close Gazebo/RViz first: this uses the light stand-in chain.
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
LAG="${LAG:-0.3}"; SECS="${SECS:-90}"; NOISE="${NOISE:-10.0}"
MODEL="${MODEL:-$HOME/ai_predictor.pt}"
NOISE="$(python3 -c "print(float('$NOISE'))")" || { echo "NOISE must be a number"; exit 1; }   # ROS parameters are typed: 25 would be an int
OUT="$HOME/pointing_logs/final_lag${LAG}"
TEST="$ROOT/Robotics/flights/trajectories/test"
mkdir -p "$OUT/run_logs" "$ROOT/Robotics/results"
ls "$TEST"/traj_turn_*.csv >/dev/null 2>&1 || { echo "no test flights: run  python3 Robotics/flights/make_flights.py --batch"; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$ROOT/Robotics/ros2_ws/install/setup.bash" || { echo "build first: cd Robotics/ros2_ws && colcon build"; exit 1; }

METHODS="pid_only kalman"
if [ -f "$MODEL" ]; then METHODS="$METHODS ai"; else echo "NOTE: no model at $MODEL, the AI runs are skipped"; fi

stop_predictors() { pkill -f "predictors/lib/predictors/kalman_predictor" 2>/dev/null || true; pkill -f "predictors/lib/predictors/ai_predictor" 2>/dev/null || true; }
trap 'stop_predictors; exit 130' INT TERM
for kind in straight turn climb waypoint random; do
  f=$(ls "$TEST"/traj_${kind}_*.csv | head -1)
  for method in $METHODS; do
    PRED=""; stub=true
    if [ "$method" = kalman ]; then
      ros2 run predictors kalman_predictor --ros-args -p lead_s:=0.3 -p noise_sigma_m:="$NOISE" > "$OUT/run_logs/predictor_${method}_${kind}.log" 2>&1 & PRED=$!
      sleep 3; stub=false
    elif [ "$method" = ai ]; then
      ros2 run predictors ai_predictor --ros-args -p model_path:="$MODEL" > "$OUT/run_logs/predictor_${method}_${kind}.log" 2>&1 & PRED=$!
      sleep 4; stub=false
    fi
    echo "== $method $kind ($SECS s, head lag $LAG s, noise $NOISE m)"
    timeout -s INT "$SECS" ros2 launch pan_tilt_bringup system.launch.py \
      flight_file:="$f" flight:="$kind" method:="$method" noise_sigma_m:="$NOISE" out_dir:="$OUT" \
      lag_tau:="$LAG" use_stub_predictor:="$stub" > "$OUT/run_logs/${method}_${kind}.log" 2>&1 || true
    [ -n "$PRED" ] && { kill "$PRED" 2>/dev/null || true; stop_predictors; wait "$PRED" 2>/dev/null || true; }
    sleep 2
  done
done
echo
python3 "$HERE/score_final.py" "$OUT" --lag "$LAG" --noise "$NOISE" --out "$ROOT/Robotics/results/live_final_lag${LAG}.md"
echo "FINAL TESTS DONE"
