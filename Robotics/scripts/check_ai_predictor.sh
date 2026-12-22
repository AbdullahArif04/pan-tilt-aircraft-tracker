#!/usr/bin/env bash
# Checks the AI predictor (Jasim). Takes about 3 minutes.
#   bash Robotics/scripts/check_ai_predictor.sh [path/to/ai_predictor.pt]
# Needs: ROS 2 Jazzy, colcon build of pan_tilt_bringup and predictors, and the model file (default ~/ai_predictor.pt).
# PASS when: unit tests pass, the AI node runs in the system, and with a 0.3 s head lag the AI points closer
# to where the aircraft IS than the no-predictor setup does (and below 0.1 deg).

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$HERE/../.."
MODEL="${1:-$HOME/ai_predictor.pt}"
OUT=$HOME/pointing_logs/check
mkdir -p "$OUT"
fail=0
say() { echo "$1"; }

say "1/3 unit tests"
if python3 -m pytest "$ROOT/Robotics/ros2_ws/src/predictors/test" -q >/dev/null 2>&1; then say "  PASS"; else say "  FAIL"; fail=1; fi

[ -f "$MODEL" ] || { say "model not found: $MODEL"; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$ROOT/Robotics/ros2_ws/install/setup.bash"
FLIGHT=$(ls "$ROOT"/Robotics/flights/trajectories/test/traj_turn_*.csv | head -1)
SECS=60

say "2/3 live run, head lag 0.3 s, turn flight, 10 m noise, $SECS s each"
for method in pid_only ai; do
  PRED=""; stub=true
  if [ "$method" = ai ]; then
    ros2 run predictors ai_predictor --ros-args -p model_path:="$MODEL" > "$OUT/predictor.log" 2>&1 & PRED=$!
    sleep 4; stub=false
  fi
  timeout -s INT $SECS ros2 launch pan_tilt_bringup system.launch.py flight_file:="$FLIGHT" \
    flight:=check method:=$method noise_sigma_m:=10.0 out_dir:="$OUT" lag_tau:=0.3 \
    use_stub_predictor:=$stub > "$OUT/launch_$method.log" 2>&1 || true
  if [ -n "$PRED" ]; then kill "$PRED" 2>/dev/null || true; pkill -f "predictors/lib/predictors/ai_predictor" 2>/dev/null || true; wait "$PRED" 2>/dev/null || true; fi
  sleep 2
done

say "3/3 scoring (error vs where the aircraft is now, after a 10 s start-up)"
NOW_PID=$(python3 "$HERE/check_log.py" "$OUT/pid_only_check.csv" --lead 0 | sed -E 's/.*RMS ([0-9.]+).*/\1/')
NOW_AI=$(python3 "$HERE/check_log.py" "$OUT/ai_check.csv" --lead 0 | sed -E 's/.*RMS ([0-9.]+).*/\1/')
echo "  no predictor: $NOW_PID deg   AI: $NOW_AI deg"
if python3 -c "import sys; a,b=float('$NOW_AI'),float('$NOW_PID'); sys.exit(0 if a<b and a<0.1 else 1)"; then
  say "  PASS (AI closer to the aircraft and below 0.1 deg)"
else
  say "  FAIL"; fail=1
fi

echo
if [ $fail -eq 0 ]; then echo "RESULT: PASS"; else echo "RESULT: FAIL (see above)"; fi
exit $fail
