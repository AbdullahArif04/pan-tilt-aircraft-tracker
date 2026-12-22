# pan_tilt_control (Mahmoud)

Keeps the pan-tilt head pointed at the aircraft: target position -> joint angles -> one PID per joint (50 Hz) -> joint velocities.

- **Build** (in WSL, outside the repo so no build files land in it): `mkdir -p ~/pan_tilt_ws && cd ~/pan_tilt_ws && colcon build --symlink-install --base-paths <repo>/Robotics`, then `source install/setup.bash`
- **Run:** `ros2 launch pan_tilt_control tracking.launch.py` (dummy circling target). Options: `target:=/abs/path/traj_turn_01.csv`, `method:=pid_only|kalman|ai`, `noise_sigma_m:=10.0`, `log:=true` (pointing log in `~/pointing_logs`), `mode:=keyboard`, `gui:=false`, `scene:=empty` (no aircraft drawn, lighter).
- **See the aircraft:** it is kilometres away, so in a second terminal run `bash "Robotics/sprint1_demo/camera.sh" aircraft` (or `head`, `sky`).
- **Only the node:** `ros2 run pan_tilt_control controller`. Reads `target_topic` (default `/aircraft/measured`; `/aircraft/predicted` for kalman and ai) and `/pan_tilt/joint_states`.
- **Publishes:** velocities on `/velocity_controller/commands` (what moves the Gazebo head) and the target angles on `/pan_tilt/joint_cmd` (the contract in `../../TOPICS.md`).
- **Tune:** edit `config/controller.yaml` and plot with `python3 scripts/step_response.py --kp 1 3 6`. Neither this nor the tests needs ROS: `python3 -m pytest test`.
- **Needs:** `pan_tilt_description`, plus `aircraft_sim` for real flights and `pan_tilt_bringup` for logs and `sprint1_demo` (in `Robotics/sprint1_demo/`) for the aircraft scene. With `method:=kalman` or `method:=ai` the launch file starts the predictor node itself (package `predictors`, build it too; `ai` also needs `model_path:=` the trained `ai_predictor.pt`, default `~/ai_predictor.pt`). Do not also start a predictor by hand: both would publish `/aircraft/predicted`.
