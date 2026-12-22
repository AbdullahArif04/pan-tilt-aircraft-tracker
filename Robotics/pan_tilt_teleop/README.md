# pan_tilt_teleop

Keyboard control for the pan-tilt head. Hold A/D to pan (left = counter-clockwise), hold W/S to tilt, press space to stop, +/- to change speed and Q to quit. The node sends `[pan, tilt]` rad/s to `/velocity_controller/commands`. It shows the live pan/tilt angles and the matching az/el, read from `/pan_tilt/joint_states`.

- Run it in its own terminal while `pan_tilt_description sim.launch.py` is up: `ros2 run pan_tilt_teleop keyboard`
- To make the move-on-hold feel snappier, lower the release timeout with `--ros-args -p repeat_hold_timeout:=0.1`. If a single tap stutters, raise `first_hold_timeout` above your terminal's key-repeat delay (default 0.6 s).
- The pure-math modules `angles.py` and `teleop_logic.py` have tests that need no ROS: `python3 -m pytest Robotics/pan_tilt_teleop/test`
- Needs `rclpy`, `sensor_msgs` and `std_msgs`.
