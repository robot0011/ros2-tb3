# tb3_sim

Gazebo Sim bringup for the official **TurtleBot3 Waffle Pi** model, with
in-GUI teleop, the `r`-key respawn service, a C++ `cmd_vel_guard` safety gate
and IMU-assisted `odom_fusion` for drift-free SLAM. No custom URDF: the robot is the stock
`share/turtlebot3_gazebo/models/turtlebot3_waffle_pi/model.sdf` and the URDF
for RViz comes from the same package.

## Files

- `launch/sim.launch.py` — starts gz sim with our world, spawns the Waffle Pi
  model with 250 Hz physics, runs `robot_state_publisher`, the ros_gz bridge,
  `reset_on_key`, `cmd_vel_guard`, `odom_fusion` and RViz
- `worlds/tb3_world.world` — simple 6 x 6 m walled arena with two boxes and
  two cylinders, local sun/ground plane (works offline, no shadows), world name
  `tb3_world`, the Gazebo `Teleop` + `KeyPublisher` GUI plugins and an optional
  `spectator_camera` for README media
- `config/ros_gz_bridge.yaml` — topics and remove/create services; bridges raw
  wheel odometry as `/odom_wheel` (the gz `/tf` bridge is disabled)
- `config/ros_gz_bridge_camera.yaml` — optional camera bridge, used only when
  `camera:=true` (the image stream is the heaviest sensor without a GPU)
- `src/cmd_vel_guard.cpp` — safety gate muxing teleop `/cmd_vel_raw` and Nav2
  `/cmd_vel_nav` into `/cmd_vel` with a front-LiDAR obstacle gate
- `src/odom_fusion.cpp` — wheel twist integrated along IMU heading -> `/odom`
  and `odom -> base_footprint` TF
- `src/reset_on_key.cpp` — respawns the model on `r` (or `/reset_robot`) and
  publishes `/robot_reset` so `odom_fusion` reinitializes
- `rviz/sim.rviz` — LiDAR, robot model, camera and odometry view

## Launch

```bash
ros2 launch tb3_sim sim.launch.py
ros2 launch tb3_sim sim.launch.py gui:=false use_rviz:=false   # headless
ros2 launch tb3_sim sim.launch.py camera:=false                # skip camera sensor
ros2 launch tb3_sim sim.launch.py gpu:=false                   # force software GL
```

Launch arguments: `use_sim_time`, `use_rviz`, `gui`, `camera`, `gpu` (force
Mesa `d3d12` on WSL2, default `true` there), `x_pose` (default 0.0), `y_pose`
(default 0.0).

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

Both zero the guard's latched teleop command before respawning, so the robot
starts at rest even if it was moving when reset was requested.

Publish to `/cmd_vel_raw` rather than `/cmd_vel` so the safety guard runs.

## cmd_vel_guard

The DiffDrive plugin drives wheel *velocity*: holding forward into an obstacle
spins the wheels and wheel odometry climbs even though the robot is stuck,
which corrupts SLAM. The guard republishes the active command at 20 Hz, but
drops forward motion while `/scan` sees an obstacle closer than
`stop_distance` in a +/-`front_half_angle` front sector, clearing again above
`clear_distance`.

It accepts two sources: teleop on `/cmd_vel_raw` (latched) and Nav2 on
`/cmd_vel_nav` (wins while messages keep arriving within `nav_timeout`; when
Nav2 stops publishing the guard outputs zero rather than resuming an old teleop
command). Defaults for Waffle Pi: `stop_distance 0.30`, `clear_distance 0.42`,
`front_half_angle 0.6` rad (+/-34 deg), `scan_timeout 1.0` s, `nav_timeout 0.5`
s. Reverse and turning always pass. The guard also subscribes to
`/robot_reset` and replaces both latched commands with zero, so respawning
never resumes old motion.

Measured: guard blocks at `Obstacle at 0.29 m: forward motion blocked` and
odometry freezes at the same pose; reset returns `/odom` to ~0.

## `odom_fusion`

The DiffDrive plugin's wheel odometry does not match the simulated body during
a spin: at `wz=1.8 rad/s` the wheel joints/odometry reached 326 deg while the
IMU measured 317 deg once the robot stopped, and the body kept coasting after
the command became zero. SLAM transformed scans with that stale heading and
smeared the map into a spiral. The plugin also integrates its own x/y pose
using that wheel-derived heading, so the pose drifts after several 180 deg
turns even when nothing is touched.

`odom_fusion` subscribes to `/odom_wheel` and `/imu`, integrates the wheel
linear velocity along the IMU heading (yaw rate also comes from the IMU), and
replaces the plugin's x/y. At startup it seeds once from the plugin pose; on
`/robot_reset` it seeds from the configured spawn pose (`spawn_x`, `spawn_y`,
`spawn_yaw`), ignores any queued `/odom_wheel` samples stamped before the reset,
and starts integrating from the first fresh post-respawn sample. It republishes
`/odom` and the `odom -> base_footprint` TF; the gz `/tf` bridge is disabled so
there is only one publisher of that transform. `robot_state_publisher` still
publishes the static `base_footprint -> base_link -> base_scan` chain from
`/joint_states`.

Measured with the stock model: after a stop the IMU/fused heading continued to
317 deg while wheel odometry stayed at 326 deg, and the saved SLAM map kept
straight walls instead of a spiral. On a 19 m cross-route drive (several 180
deg turns) fused `/odom` ended at `(-0.05, -0.02) m` against ground truth
`(-0.10, -0.05) m`; the raw plugin pose had drifted to `(0.86, -0.77) m`.
Reset publishes `/robot_reset`, after which fused `/odom` returns to `(0, 0)`
with heading 0.

## Spectator camera

`tb3_world.world` includes a static `spectator_camera` (1280x720 @ 10 Hz,
`always_on=false`) used for the README screenshots/GIF and the `tb3_web`
dashboard's Gazebo environment panel. It is not bridged or launched by
`sim.launch.py` by default, so the sensor renders nothing until its topic is
subscribed. `tb3_web/launch/web.launch.py` starts a `spectator_bridge` using
`config/ros_gz_bridge_spectator.yaml` when the web stack runs; the dashboard's
orbit/pan/zoom controls move the camera model via the bridged Gazebo service
`/world/tb3_world/set_pose` (`ros_gz_interfaces/srv/SetEntityPose`). To
inspect the view manually:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/spectator/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
ros2 run rqt_image_view rqt_image_view /spectator/image_raw
```

The image bridge is one-way from gz to ROS.

## Bridge notes

- The stock TurtleBot3 bridge maps `/cmd_vel` to `geometry_msgs/msg/TwistStamped`;
  our bridge keeps `geometry_msgs/msg/Twist` so `cmd_vel_guard`, Nav2 and the
  web dashboard can publish to `/cmd_vel` directly.
- gz topics match the model's plugins: `cmd_vel`, `odom` (bridged as
  `/odom_wheel`), `scan`, `imu`, `camera/image_raw`, `camera/camera_info`,
  `joint_states`. The gz `/tf` bridge is intentionally off: `odom_fusion`
  publishes `odom -> base_footprint` and `robot_state_publisher` publishes the
  static robot chain.
- Services are `/world/tb3_world/remove/blocking` and
  `/world/tb3_world/create/blocking` (used by `reset_on_key` so each respawn
  waits for Gazebo to finish the previous step).

## Performance on WSL2

On WSL2 the GPU is available through `/dev/dxg`, but Mesa does not select its
`d3d12` driver by itself: GL reports `llvmpipe` (CPU rasterizer) and gz-sim logs
`MESA-EGL: warning: egl: failed to create dri2 screen`. Setting
`MESA_LOADER_DRIVER_OVERRIDE=d3d12` + `GALLIUM_DRIVER=d3d12` switches rendering
to the real GPU (`GL_RENDERER: D3D12 (<your GPU>)`).

`sim.launch.py` sets both automatically when `/dev/dxg` exists, controlled by
the `gpu` launch argument (default `true` on WSL2, ignored elsewhere). If the
driver fails to start Mesa falls back to `llvmpipe`, so it is safe to leave on.

Measured on this machine (AMD RX 6600 XT, headless server, camera + LiDAR + IMU
bridged, 12 CPUs):

| Renderer | gz-sim CPU | `/scan` | RTF |
|---|---|---|---|
| `llvmpipe` | ~152% of one core | 9.9 Hz | 0.99 |
| `D3D12` GPU | ~42% of one core | 10.0 Hz | 1.00 |

The world is also tuned so the CPU path stays usable, e.g. `make sim-headless`
with `gpu:=false`:

| Physics | gz-sim CPU | `/scan` | RTF |
|---|---|---|---|
| 1000 Hz (1 ms) | ~88% of one core | 10.0 Hz | 1.00 |
| 250 Hz (4 ms) | ~49% of one core | 10.0 Hz | 1.00 |

The camera is the most expensive sensor on software rendering: a 640x480 RGB
stream at 30 Hz costs about as much as everything else together (~152% vs ~66%
of one core), so `slam.launch.py` and the headless Makefile targets pass
`camera:=false`.

Check the renderer with:

```bash
sudo apt install mesa-utils
MESA_LOADER_DRIVER_OVERRIDE=d3d12 GALLIUM_DRIVER=d3d12 \
  glxinfo -B | grep -E "OpenGL vendor|OpenGL renderer"
```
