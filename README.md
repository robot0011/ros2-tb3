# ros2-tb3

Autonomy stack for the **TurtleBot3 Waffle Pi** in Gazebo Sim (gz sim) on ROS 2.
Instead of a hand-rolled URDF this repo uses the stock `turtlebot3_gazebo`
Waffle Pi model, so the same description and parameters apply to the real
robot.

## Packages

| Package | What it does |
|---|---|
| [`tb3_sim`](tb3_sim) | Gazebo Sim world with in-GUI teleop, ros_gz bridge, `r`-key respawn, `cmd_vel_guard` safety gate and IMU-assisted `odom_fusion` |
| [`tb3_slam`](tb3_slam) | 2D LiDAR SLAM with `slam_toolbox` (online async) + RViz |
| `tb3_nav` | Nav2 parameters and bringup for Waffle Pi *(planned)* |
| `tb3_autonomy` | C++ frontier explorer that drives the robot until the map is complete *(planned)* |
| `tb3_web` | rosbridge + `web_video_server` bringup *(planned)* |
| `web/` | React + Vite + roslibjs dashboard: teleop, live map, camera, click-to-goal *(planned)* |

## Install

```bash
sudo apt install ros-lyrical-turtlebot3-gazebo \
                 ros-lyrical-slam-toolbox ros-lyrical-nav2-bringup \
                 ros-lyrical-nav2-map-server
```

## Run

Build from a colcon workspace that contains this repo (e.g. `~/ros2_ws/src/ros2-tb3`):

```bash
colcon build --symlink-install --packages-select tb3_sim tb3_slam
source install/setup.bash
```

Simulation (Gazebo + RViz):

```bash
ros2 launch tb3_sim sim.launch.py
# headless: ros2 launch tb3_sim sim.launch.py gui:=false use_rviz:=false
# lighter:  ros2 launch tb3_sim sim.launch.py camera:=false
```

SLAM:

```bash
ros2 launch tb3_slam slam.launch.py
# rviz:=false to skip the SLAM RViz layout
```

Drive it from the Gazebo Teleop panel (click the 3D view, use the on-screen pad),
from a terminal with `teleop_twist_keyboard` remapped to `/cmd_vel_raw`, or:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

Press `r` in the Gazebo window to respawn the robot at the spawn pose without
restarting the simulator, or call the service:

```bash
ros2 service call /reset_robot std_srvs/srv/Trigger "{}"
```

## Makefile shortcuts

The repo includes a `Makefile` that assumes it is checked out at
`~/ros2_ws/src/ros2-tb3`:

```bash
make help          # list targets
make build         # colcon build --symlink-install --packages-select tb3_sim tb3_slam
make sim           # Gazebo + RViz
make sim-headless  # Gazebo without GUI/RViz (camera bridge off too)
make slam          # simulation + slam_toolbox + RViz
make slam-headless # simulation + slam_toolbox without GUI/RViz
make map           # save the live /map to tb3_slam/maps/tb3_world
make reset         # call /reset_robot (same as pressing r)
make clean         # remove build/install dirs for tb3_sim + tb3_slam
```

Override defaults on the command line, e.g. `make sim ARGS="camera:=false"` or
`make build WS=/path/to/ros2_ws`. `make build` sources the ROS distro
(`ROS_DISTRO`, default `lyrical`) and the workspace install automatically.

## Architecture

```text
Teleop GUI / teleop_twist_keyboard
        |  /cmd_vel_raw
        v
   ros_gz_bridge -> cmd_vel_guard -> /cmd_vel -> ros_gz_bridge -> DiffDrive
                                                                    |
                                                       /odom_wheel + /imu
                                                                    v
                                                             odom_fusion
                                                                    |
                                            /odom + odom->base_footprint TF
                                                                    v
                                                     slam_toolbox / future Nav2
```

`tb3_sim` brings its own bridge and world instead of using the stock launch
files, so teleop can be gated by `cmd_vel_guard`. The stock TurtleBot3 bridge
maps `/cmd_vel` as `TwistStamped`; we keep plain `geometry_msgs/msg/Twist`
so Nav2 and the web dashboard can publish to `/cmd_vel` directly later.

### `cmd_vel_guard`

The stock DiffDrive plugin controls wheel *velocity*: if you hold forward
against a wall the wheels spin in place, wheel odometry runs away and the SLAM
map drifts. `cmd_vel_guard` sits between teleop and the robot and drops
forward motion when the front sector sees an obstacle closer than
`stop_distance` (default 0.30 m for Waffle Pi), clearing again above
`clear_distance` (0.42 m, hysteresis). Turning and reversing always pass, and
the last command is republished at 20 Hz so single-message teleop tools still
get stopped.

Parameters (all set in `tb3_sim/launch/sim.launch.py`):
`stop_distance`, `clear_distance`, `front_half_angle` (rad, +/-0.6 = +/-34 deg),
`scan_timeout`.

### `odom_fusion`

The DiffDrive plugin computes odometry from wheel joint motion. In simulation
the body does not stop exactly with the wheels: at `wz=1.8 rad/s` the wheel
joints/odometry reached 326 deg while the IMU measured 317 deg at rest, and the
body kept coasting after the command went to zero. A scan transformed with that
stale heading is sheared by `slam_toolbox`, especially during an in-place spin.

`odom_fusion` keeps x/y from wheel odometry (`/odom_wheel`) but takes heading
and angular velocity from `/imu`. It publishes the corrected `/odom` and owns
the `odom -> base_footprint` TF; `robot_state_publisher` supplies the remaining
static chain. The Gazebo `/tf` bridge is disabled to avoid a duplicate
transform publisher. Reset publishes `/robot_reset`, which makes the node
reinitialize after a respawn.

### World

`tb3_sim/worlds/tb3_world.world` is a simple 6 x 6 m walled arena with four
obstacles (two boxes and two cylinders), a local sun/ground plane without
shadows, and 250 Hz physics, so the SLAM map stays readable, launch works
offline and the CPU keeps up without a GPU. World name is `tb3_world`
(matching the bridge service names for remove/create). The Gazebo `Teleop`
and `KeyPublisher` GUI plugins are included, publishing to `/cmd_vel_raw` and
`/keyboard/keypress`.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | Gazebo Teleop GUI -> ROS (through bridge) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `cmd_vel_guard` / external -> Gazebo DiffDrive |
| `/odom_wheel` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive -> `odom_fusion` (raw wheel pose) |
| `/odom` | `nav_msgs/msg/Odometry` | `odom_fusion` -> SLAM / Nav2 (IMU-corrected heading) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo -> ROS (LDS-01, frame `base_scan`) |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo -> `odom_fusion` |
| `/robot_reset` | `std_msgs/msg/Empty` | `reset_on_key` -> `odom_fusion` after respawn |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo -> ROS (frame `camera_rgb_frame`, only with `camera:=true`) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo -> ROS (only with `camera:=true`) |
| `/joint_states`, `/clock` | standard | Gazebo -> ROS |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom_fusion` (`odom->base_footprint`), `robot_state_publisher` (static chain), `slam_toolbox` (`map->odom`) |

## Verification

- TurtleBot3 Waffle Pi spawns in `tb3_world`, `/odom` starts at 0.
- `/scan` arrives at ~8 Hz with software rendering (10 Hz target rate, see
  [Performance on WSL2](#performance-on-wsl2)).
- `/cmd_vel_raw` -> guard -> `/cmd_vel` -> robot moves (`odom x` increases).
- Forward motion is blocked with guard log `Obstacle at 0.29 m: forward motion blocked`,
  odometry freezes (no wheel spin).
- Spin test at `wz=1.8 rad/s`: fused `/odom` follows IMU heading through the
  post-stop coast (wheel odom 326 deg vs IMU/fused 317 deg), and the saved map
  keeps straight walls instead of the previous spiral smear. slam_toolbox is
  configured with `check_min_dist_and_heading_precisely: true` so pure rotation
  also adds map nodes.
- `ros2 service call /reset_robot std_srvs/srv/Trigger "{}"` returns
  `Respawning waffle_pi` and `/odom` goes back to ~0 with heading 0.
- `tb3_slam` builds `/map` (119x119 cells in the 6 x 6 m arena) and publishes
  `map -> odom`.

## Performance on WSL2

Gazebo is heavy here because this WSL2 setup has **no GPU passthrough**, so
every pixel is drawn on the CPU:

- `/dev/dri/card0` and `/dev/dri/renderD128` exist but are the `vgem` stub
  (`DRIVER=faux_driver`), not a real GPU.
- gz-sim logs `MESA-EGL: warning: egl: failed to create dri2 screen` and Mesa
  falls back to `kms_swrast` (software rasterizer) instead of `d3d12`.
- The GUI window, RViz and the Waffle Pi's 360-ray GPU LiDAR all share that
  software renderer, so `/scan` runs at ~8 Hz instead of 10 Hz and RTF is ~0.8
  while the whole demo runs.

What the world does about it:

- Physics runs at **250 Hz (4 ms steps)** instead of Gazebo's 1000 Hz default.
  A diff-drive robot on flat ground does not need 1 ms steps; measured gz-sim
  CPU went from ~88% to ~49% of one core with `/scan` still at 10 Hz.
- The sun does not cast shadows (`cast_shadows=false`), which is a per-pixel
  cost the SLAM map never shows.
- The camera bridge is optional. The 640x480 @ 30 Hz image stream costs about
  as much as everything else together (~152% vs ~66% of one core), so
  `slam.launch.py` and the headless Makefile targets pass `camera:=false`.
- Nothing else is removed: the model stays the stock ROBOTIS Waffle Pi.

Further options if it still feels slow:

```bash
make sim-headless    # no Gazebo GUI
make slam-headless   # no Gazebo GUI and no RViz
```

To get real GPU rendering, update WSLg from Windows (`wsl --update`) and check
that OpenGL no longer reports `llvmpipe`:

```bash
sudo apt install mesa-utils
glxinfo -B | grep -E "OpenGL vendor|OpenGL renderer"
```

## Next

- `tb3_nav`: Nav2 costmap/controller params for Waffle Pi + bringup launch.
- `tb3_autonomy`: C++ frontier explorer using the `/map` occupancy grid.
- `tb3_web` + `web/`: rosbridge + React dashboard for teleop, live map, camera
  and click-to-goal (rosbridge stays bound to localhost/LAN; it has no auth of
  its own).

## License

MIT — see [LICENSE](LICENSE). The TurtleBot3 description, meshes, worlds and
model SDF remain under their own licenses in the `turtlebot3_gazebo` package
(ROBOTIS / Apache-2.0).
