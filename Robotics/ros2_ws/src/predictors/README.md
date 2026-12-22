# predictors: Kalman predictor (Marwa), AI predictor (Jasim), demo nodes and windows

Every predictor node subscribes to `/aircraft/measured` (noisy position, 10 Hz) and publishes `/aircraft/predicted`:
where the aircraft will be a lead time later. See `AIE401_Final_Report.pdf` in the repository root for the design and results.

| File | What it is |
|---|---|
| `predictors/aircraft_kalman.py`, `kalman_predictor_node.py` | constant-velocity Kalman filter and its ROS node (also publishes the forecast path) |
| `predictors/ai_model.py`, `ai_predictor_node.py` | GRU model (no ROS) and its ROS node; model file `Robotics/models/ai_predictor_extreme.pt` |
| `training/train_ai_predictor.py`, `evaluate_kalman.py` | training and test scripts for the AI, and the Kalman evaluation |
| `predictors/demo_pointing.py`, `head_control.py` | demo nodes: `predictive_tracker` (steers the Gazebo head) and `demo_readout` (NOW / AHEAD numbers) |
| `predictors/presentation_view.py`, `compare_view.py`, `trails_view.py` | the three demo windows |
| `predictors/scene_labels.py`, `chase_camera.py`, `smooth_aircraft_relay.py`, `aircraft_control.py`, `scope_view.py`, `live_plot.py` | RViz labels, Gazebo camera, smooth aircraft motion, fly-it-yourself panel, head view, live graph |
| `launch/ai_demo.launch.py`, `launch/compare_demo.launch.py` | the demo launch files (started by `Robotics/scripts/run_*.sh`) |
| `test/` | unit tests (no ROS needed; the AI tests need torch) |

Run: `export MODEL=$PWD/Robotics/models/ai_predictor_extreme.pt; bash Robotics/scripts/run_compare.sh turn_001 ai`
