# tb3_sim

Gazebo Sim bringup for the official **TurtleBot3 Waffle Pi** model, with
in-GUI teleop, the `r`-key respawn service, a C++ `cmd_vel_guard` safety gate
and IMU-assisted `odom_fusion` for drift-free SLAM. No custom URDF: the robot is the stock
`share/turtlebot3_gazebo/models/turtlebot3_waffle_pi/model.sdf` and the URDF
for RViz comes from the same package.

## Files

- `launch/sim.launch.py` — starts gz sim with our world, spawns the Waffle Pi
  model, runs `robot_state_publisher`, the ros_gz bridge, `reset_on_key`,
  `cmd_vel_guard`, `odom_fusion` and RViz
- `worlds/tb3_world.world` — simple 6 x 6 m walled arena with two boxes and
  two cylinders, local sun/ground plane (works offline), world name
  `tb3_world`, and the Gazebo `Teleop` + `KeyPublisher` GUI plugins
- `config/ros_gz_bridge.yaml` — topics and remove/create services; bridges raw
  wheel odometry as `/odom_wheel` (the gz `/tf` bridge is disabled)
- `src/cmd_vel_guard.cpp` — safety gate between teleop and the DiffDrive plugin
- `src/odom_fusion.cpp` — wheel pose + IMU heading -> `/odom` and
  `odom -> base_footprint` TF
- `scripts/reset_on_key.py` — respawns the model on `r` (or `/reset_robot`) and
  publishes `/robot_reset` so `odom_fusion` reinitializes
- `rviz/sim.rviz` — LiDAR, robot model, camera and odometry view

## Launch

```bash
ros2 launch tb3_sim sim.launch.py
ros2 launch tb3_sim sim.launch.py gui:=false use_rviz:=false   # headless
```

Launch arguments: `use_sim_time`, `use_rviz`, `gui`, `x_pose` (default 0.0),
`y_pose` (default 0.0).

## Teleop and reset

Click the Gazebo 3D view and use the Teleop pad / arrow keys; the plugin
publishes to `/cmd_vel_raw` (limits 0.26 m/s, 1.8 rad/s matching Waffle Pi).
From a terminal:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

Press `r` in the Gazebo window, or:

```bash
ros2 service call /reset_robot std_srvs/srv/Trigger "{}"
```

Publish to `/cmd_vel_raw` rather than `/cmd_vel` so the safety guard runs.

## cmd_vel_guard

The DiffDrive plugin drives wheel *velocity*: holding forward into an obstacle
spins the wheels and wheel odometry climbs even though the robot is stuck,
which corrupts SLAM. The guard republishes the last command at 20 Hz, but
drops forward motion while `/scan` sees an obstacle closer than
`stop_distance` in a +/-`front_half_angle` front sector, clearing again above
`clear_distance`.

Defaults for Waffle Pi: `stop_distance 0.30`, `clear_distance 0.42`,
`front_half_angle 0.6` rad (+/-34 deg), `scan_timeout 1.0` s. Reverse and
turning always pass.

Measured: guard blocks at `Obstacle at 0.29 m: forward motion blocked` and
odometry freezes at the same pose; reset returns `/odom` to ~0.

## `odom_fusion`

The DiffDrive plugin's wheel odometry does not match the simulated body during
a spin: at `wz=1.8 rad/s` the wheel joints/odometry reached 326 deg while the
IMU measured 317 deg once the robot stopped, and the body kept coasting after
the command became zero. SLAM transformed scans with that stale heading and
smeared the map into a spiral.

`odom_fusion` subscribes to `/odom_wheel` and `/imu`, keeps x/y from the wheel
pose, and replaces yaw/angular velocity with the IMU values. It republishes
`/odom` and the `odom -> base_footprint` TF; the gz `/tf` bridge is disabled so
there is only one publisher of that transform. `robot_state_publisher` still
publishes the static `base_footprint -> base_link -> base_scan` chain from
`/joint_states`.

Measured with the stock model: after a stop the IMU/fused heading continued to
317 deg while wheel odometry stayed at 326 deg, and the saved SLAM map kept
straight walls instead of a spiral. Reset publishes `/robot_reset`, after
which fused `/odom` returns to `(0, 0)` with heading 0.

## Bridge notes

- The stock TurtleBot3 bridge maps `/cmd_vel` to `geometry_msgs/msg/TwistStamped`;
  our bridge keeps `geometry_msgs/msg/Twist` so `cmd_vel_guard`, Nav2 and the
  web dashboard can publish to `/cmd_vel` directly.
- gz topics match the model's plugins: `cmd_vel`, `odom` (bridged as
  `/odom_wheel`), `scan`, `imu`, `camera/image_raw`, `camera/camera_info`,
  `joint_states`. The gz `/tf` bridge is intentionally off: `odom_fusion`
  publishes `odom -> base_footprint` and `robot_state_publisher` publishes the
  static robot chain.
- Services are `/world/tb3_world/remove` and `/world/tb3_world/create`
  (used by `reset_on_key.py`).
