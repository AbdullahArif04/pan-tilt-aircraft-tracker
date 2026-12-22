# Simulated Pan-Tilt Tracker for Aircraft (AIE401)

A simulated pan-tilt head keeps pointing at a simulated aircraft 2 to 20 km away. The radar position is noisy (about 10 m) and the head
reacts late, so a **predictor** (Kalman filter or AI) tells the head where the aircraft will be a moment from now.
ROS 2 Jazzy + Gazebo Harmonic + RViz on **Ubuntu 24.04**. Full explanation, results and code description: **[AIE401_Final_Report.pdf](AIE401_Final_Report.pdf)**.

**Team:** Abdullah Arif (integration and testing), Mahmoud Husham (robot model and PID controller), Marwa Mursi (replay node and Kalman predictor),
Jasim Aboulabdah (AI predictor and live demo), Rafay Qureshi (flight generator), Mohammad Abdullah (accuracy metrics).

**Result in one line:** with a head that lags 0.3 s, the pointing error falls from 0.142 deg (no predictor) to 0.029 deg (Kalman) and 0.030 deg (AI).

## Requirements
Ubuntu 24.04 (or WSL2 with Ubuntu 24.04 and WSLg for the windows), about 10 GB free. On WSL clone into the Linux home (`~`), not into `/mnt/c`.

## Install and build (once)
```bash
git clone https://github.com/AbdullahArif04/pan-tilt-aircraft-tracker.git
cd pan-tilt-aircraft-tracker
bash Robotics/scripts/install_ros_jazzy.sh            # skip if `ls /opt/ros/jazzy` shows files (needs sudo, about 15 min)
pip install --user --break-system-packages numpy scipy matplotlib torch opencv-python pytest   # CPU torch is enough
python3 Robotics/flights/make_flights.py --batch      # makes the test flights (about a minute)
python3 Robotics/scripts/make_extreme_flights.py      # optional: the hard flights (extreme_001, near_001 ...)
bash Robotics/sprint1_demo/run_demo.sh                # builds the Gazebo world and robot into ~/sprint1_ws; close the demo with Ctrl+C
cd Robotics/ros2_ws && colcon build && cd ../..       # builds the ROS packages
export MODEL=$PWD/Robotics/models/ai_predictor_extreme.pt     # the trained AI model (needed only for the AI runs)
```

## Run
| Command | What it does |
|---|---|
| `bash Robotics/scripts/run_presentation.sh turn_001 kalman` | Gazebo + one window: the flight, the head's trace and live predicted-against-real graphs (`ai`, `kalman` or `none`) |
| `bash Robotics/scripts/run_compare.sh turn_001 ai` | no predictor / Kalman / AI side by side (Trails view), Compare view, RViz and Gazebo. Use `extreme_001` for a hard flight, `manual` to fly the aircraft yourself |
| `bash Robotics/scripts/run_baseline_demo.sh turn_001`, `run_kalman_demo.sh`, `run_ai_demo.sh` | the Gazebo + RViz demo with one method |
| `ros2 launch pan_tilt_control tracking.launch.py method:=kalman` | the full chain with the PID controller (`pid_only`, `kalman` or `ai`) |
| `bash Robotics/scripts/check_ai_predictor.sh $MODEL` | pass/fail check without windows (no predictor against AI) |
| `bash Robotics/scripts/smoke_test.sh` | whole chain with stand-in nodes, prints the RMS pointing error |
| `bash Robotics/scripts/run_final_tests.sh` | accuracy test: 5 flight types x 3 methods (about 25 min) |
| `python3 Robotics/scripts/offline_compare.py --lag 0.3 --per-kind 1 --seeds 1 --seconds 90` | the same comparison without ROS (needs only numpy) |
| `python3 -m pytest Robotics -q` | all unit tests (159 pass, 1 skipped) |

Slow computer? Add `gui:=false` or `show_rviz:=false` to the demo commands. Ctrl+C stops everything. Gazebo's window can crash at start on WSL: start again.

## What is where
```
Robotics/flights/            flight generator and sample flights (Rafay)
Robotics/pan_tilt_description/  robot model: URDF, ros2_control, Gazebo and RViz launch (Mahmoud)
Robotics/pan_tilt_teleop/    keyboard control of the head (Mahmoud)
Robotics/sprint1_demo/       Gazebo world, aircraft relay, demo tracker (Abdullah)
Robotics/ros2_ws/TOPICS.md   topic names, units and joint conventions
Robotics/ros2_ws/src/aircraft_sim/      replay node: true and noisy position (Marwa)
Robotics/ros2_ws/src/pan_tilt_control/  PID tracking controller (Mahmoud)
Robotics/ros2_ws/src/pan_tilt_bringup/  launch file, pointing logger, stand-in nodes (Abdullah)
Robotics/ros2_ws/src/predictors/        Kalman predictor (Marwa), AI predictor (Jasim), demo nodes and windows, training script
Robotics/models/             trained AI model (ai_predictor_extreme.pt)
Robotics/scripts/            run, test and scoring scripts
```
