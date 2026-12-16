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
| [`tb3_nav`](tb3_nav) | Nav2 bringup and parameters: AMCL on the saved map, NavFn planner, Regulated Pure Pursuit, RViz layout and reset re-seeding |
| `tb3_autonomy` | C++ frontier explorer that drives the robot until the map is complete *(planned)* |
| [`tb3_web`](tb3_web) | `rosbridge_server` + `web_video_server` + static dashboard server |
| [`web/`](web) | React + Vite + roslibjs dashboard: live map, camera, Gazebo spectator view, click-to-goal, teleop and reset |

## Media

| Gazebo Sim arena | SLAM map |
|---|---|
| ![Gazebo Sim arena with Waffle Pi, two boxes and two cylinders](docs/media/arena.png) | ![2D occupancy map of the arena built by slam_toolbox](docs/media/slam_map.png) |

![SLAM map building while the robot drives around the arena](docs/media/slam_build.gif)

| Web dashboard (headless Nav2 + camera + Gazebo view) |
|---|
| ![TB3 Web Console in a browser: map and camera on top, live Gazebo environment view in the middle, teleop and navigation controls below](docs/media/web_dashboard.png) |

The GIF is a time-lapse of a headless SLAM session: the Waffle Pi drives a
19 m cross route along the centre lines of the arena while `slam_toolbox`
adds scans to `/map`. The arena still comes from the optional
`spectator_camera` model in `tb3_world.world`; the final map is committed as
[`tb3_slam/maps/tb3_world.yaml`](tb3_slam/maps/tb3_world.yaml).

## Install

```bash
sudo apt install ros-lyrical-turtlebot3-gazebo \
                 ros-lyrical-slam-toolbox ros-lyrical-nav2-bringup \
                 ros-lyrical-nav2-map-server \
                 ros-lyrical-rosbridge-suite ros-lyrical-web-video-server
```

## Run

Build from a colcon workspace that contains this repo (e.g. `~/ros2_ws/src/ros2-tb3`):

```bash
colcon build --symlink-install --packages-select tb3_sim tb3_slam tb3_nav tb3_web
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

Nav2 (localizes with AMCL on the committed SLAM map):

```bash
ros2 launch tb3_nav nav.launch.py
# headless: ros2 launch tb3_nav nav.launch.py gui:=false rviz:=false
# send a goal in another terminal:
ros2 run tb3_nav send_goal.py 2.0 2.0
# or raw action:
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}}" --feedback
```

See [`tb3_nav/README.md`](tb3_nav/README.md) for launch arguments, TF/command
flow and parameters.

Web dashboard (works without Gazebo/RViz windows, including WSL2/WSLg where the
GUI compositor crashes):

```bash
make web
# same as: ros2 launch tb3_web web_nav.launch.py
# then open http://localhost:8000 in the Windows or Linux browser
```

`make web` starts headless Nav2 with `camera:=true` plus rosbridge, the static
dashboard server and `web_video_server`. If sim/Nav2 is already running, start
only the bridge with `ros2 launch tb3_web web.launch.py` (or `make web-bridge`).
The browser puts the live `/map` top-left and camera top-right, the live
Gazebo spectator view of the arena below them, and teleop + navigation/reset
controls at the bottom. The Gazebo view is adjustable: drag to orbit,
Shift/right-drag to pan, wheel to zoom, plus Reset view and Top view presets.
Those controls move `spectator_camera` via the bridged
`/world/tb3_world/set_pose` service (`ros_gz_interfaces/srv/SetEntityPose`).
The dashboard sends `NavigateToPose` goals on map click and calls
`/reset_robot`. See
[`tb3_web/README.md`](tb3_web/README.md) for ports, launch arguments, rebuilds
and the `host:=0.0.0.0` LAN security note.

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

When Nav2 is running, `tb3_nav` also re-seeds AMCL at the spawn pose on the
same reset event.

## Makefile shortcuts

The repo includes a `Makefile` that assumes it is checked out at
`~/ros2_ws/src/ros2-tb3`:

```bash
make help          # list targets
make build         # colcon build --symlink-install --packages-select tb3_sim tb3_slam tb3_nav tb3_web
make sim           # Gazebo + RViz
make sim-headless  # Gazebo without GUI/RViz (camera bridge off too)
make slam          # simulation + slam_toolbox + RViz
make slam-headless # simulation + slam_toolbox without GUI/RViz
make nav           # simulation + Nav2 (AMCL on saved map) + RViz
make nav-headless  # simulation + Nav2 without GUI/RViz
make web           # headless Nav2 + camera + web dashboard (open http://localhost:8000)
make web-bridge    # only rosbridge + web_video_server + dashboard (stack already running)
make web-build     # rebuild web/dist with npm after editing web/
make goal GOAL_X=2.0 GOAL_Y=2.0  # send NavigateToPose goal (optional GOAL_YAW)
make map           # save the live /map to tb3_slam/maps/tb3_world
make reset         # call /reset_robot (same as pressing r)
make gpu           # show the OpenGL renderer (llvmpipe vs Mesa d3d12)
make clean         # remove build/install dirs for tb3_sim + tb3_slam + tb3_nav + tb3_web
```

Override defaults on the command line, e.g. `make sim ARGS="camera:=false"` or
`make build WS=/path/to/ros2_ws`. `make build` sources the ROS distro
(`ROS_DISTRO`, default `lyrical`) and the workspace install automatically.

## Architecture

```text
Teleop GUI / teleop_twist_keyboard          Nav2 (AMCL + NavFn + RPP)
        |  /cmd_vel_raw                      |  /cmd_vel_nav
        v                                    v
   ros_gz_bridge -> cmd_vel_guard -> /cmd_vel -> ros_gz_bridge -> DiffDrive
                                                                    |
                                                       /odom_wheel + /imu
                                                                    v
                                                             odom_fusion
                                                                    |
                                            /odom + odom->base_footprint TF
                                                                    v
                                          slam_toolbox / Nav2 localization
```

`tb3_sim` brings its own bridge and world instead of using the stock launch
files, so teleop can be gated by `cmd_vel_guard`. The stock TurtleBot3 bridge
maps `/cmd_vel` as `TwistStamped`; we keep plain `geometry_msgs/msg/Twist`
so Nav2, teleop and the web dashboard share the same un-stamped command path.
`tb3_web` adds the browser front-end over rosbridge and `web_video_server`; the
map/pose/plan/command/reset data flow is documented in
[`tb3_web/README.md`](tb3_web/README.md).

### `cmd_vel_guard`

The stock DiffDrive plugin controls wheel *velocity*: if you hold forward
against a wall the wheels spin in place, wheel odometry runs away and the SLAM
map drifts. `cmd_vel_guard` sits between teleop and the robot and drops
forward motion when the front sector sees an obstacle closer than
`stop_distance` (default 0.30 m for Waffle Pi), clearing again above
`clear_distance` (0.42 m, hysteresis). Turning and reversing always pass, and
the last command is republished at 20 Hz so single-message teleop tools still
get stopped. The latch is cleared to zero on `/robot_reset` (press `r` or call
`/reset_robot`) so the respawned robot starts at rest.

Parameters (all set in `tb3_sim/launch/sim.launch.py`):
`stop_distance`, `clear_distance`, `front_half_angle` (rad, +/-0.6 = +/-34 deg),
`scan_timeout`.

### `odom_fusion`

The DiffDrive plugin computes wheel odometry from wheel joint motion. Two
things go wrong in simulation:

- The body does not stop exactly with the wheels: at `wz=1.8 rad/s` the wheel
  joints/odometry reached 326 deg while the IMU measured 317 deg at rest, and
  the body kept coasting after the command went to zero. A scan transformed
  with that stale heading is sheared by `slam_toolbox`, especially during an
  in-place spin.
- The plugin also integrates its own pose with that wheel-derived heading.
  After several 180 deg turns on a 19 m cross route its x/y had drifted to
  `(0.86, -0.77) m` while Gazebo's ground truth was `(-0.10, -0.05) m`.

`odom_fusion` therefore drops the plugin's pose x/y and integrates the wheel
linear velocity from `/odom_wheel` along the heading from `/imu` (and takes
yaw rate from the IMU). It seeds once from the plugin pose at startup; on
`/robot_reset` it seeds from the configured spawn pose and discards pre-reset
samples until the fresh robot starts publishing. It publishes the fused `/odom`
and owns the `odom -> base_footprint` TF; `robot_state_publisher` supplies the
remaining static chain. The Gazebo `/tf` bridge is disabled to avoid a duplicate
transform publisher.

On the same cross-route drive, the fused `/odom` finished at
`(-0.05, -0.02) m` against ground truth `(-0.10, -0.05) m`, and the saved map
kept straight walls and all four obstacles.

### Navigation

`tb3_nav` localizes on the saved map with AMCL, plans with NavFn (A*) and
drives with Regulated Pure Pursuit (max 0.22 m/s, rotate-to-heading). Nav2's
`controller_server` and `behavior_server` publish plain
`geometry_msgs/msg/Twist` on `/cmd_vel_nav`; `cmd_vel_guard` muxes that with
teleop and applies the same front-LiDAR safety gate before `/cmd_vel`. Resetting
publishes `/robot_reset`, which resets both fused odometry and AMCL at the
spawn pose.

### World

`tb3_sim/worlds/tb3_world.world` is a simple 6 x 6 m walled arena with four
obstacles (two boxes and two cylinders), a local sun/ground plane without
shadows, and 250 Hz physics, so the SLAM map stays readable, launch works
offline and the CPU keeps up without a GPU. World name is `tb3_world`
(matching the bridge service names for remove/create). The Gazebo `Teleop`
and `KeyPublisher` GUI plugins are included, publishing to `/cmd_vel_raw` and
`/keyboard/keypress`. A static `spectator_camera` model provides the
`spectator/image_raw` gz topic used for the README media and the web
dashboard's Gazebo panel; it has `always_on=false` and nothing bridges it by
default, so it renders only while subscribed (the `tb3_web` bridge does this
when the dashboard stack is running). The web stack also bridges the Gazebo
`/world/tb3_world/set_pose` service as `ros_gz_interfaces/srv/SetEntityPose`
so the dashboard's orbit/pan/zoom controls can move the spectator camera.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | Gazebo Teleop GUI -> ROS (through bridge) |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | Nav2 controller/behaviors -> `cmd_vel_guard` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `cmd_vel_guard` / external -> Gazebo DiffDrive |
| `/odom_wheel` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive -> `odom_fusion` (raw wheel pose + twist) |
| `/odom` | `nav_msgs/msg/Odometry` | `odom_fusion` -> SLAM / Nav2 (wheel twist integrated along IMU heading) |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo -> ROS (LDS-01, frame `base_scan`) |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo -> `odom_fusion` |
| `/robot_reset` | `std_msgs/msg/Empty` | `reset_on_key` -> `odom_fusion` after respawn |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo -> ROS (frame `camera_rgb_frame`, only with `camera:=true`) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo -> ROS (only with `camera:=true`) |
| `/spectator/image_raw` | `sensor_msgs/msg/Image` | Gazebo `spectator_camera` -> ROS (only while `tb3_web` bridge runs) |
| `/joint_states`, `/clock` | standard | Gazebo -> ROS |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom_fusion` (`odom->base_footprint`), `robot_state_publisher` (static chain), `slam_toolbox` (`map->odom`) |

The `spectator_camera` gz topic `/spectator/image_raw` is not bridged by
`sim.launch.py`; `tb3_web/launch/web.launch.py` starts a `spectator_bridge`
using [`tb3_sim/config/ros_gz_bridge_spectator.yaml`](tb3_sim/config/ros_gz_bridge_spectator.yaml)
for the dashboard's Gazebo panel. It also starts `spectator_pose_bridge` to
expose `/world/tb3_world/set_pose` (`ros_gz_interfaces/srv/SetEntityPose`) for
the panel's camera-move controls. To view the image stream manually while
recording media:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  '/spectator/image_raw@sensor_msgs/msg/Image[gz.msgs.Image'
```

## Verification

- TurtleBot3 Waffle Pi spawns in `tb3_world`, `/odom` starts at 0.
- `/scan` arrives at ~10 Hz (drops to ~8 Hz if the GPU path is disabled, see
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
  `Respawning waffle_pi`, clears the latched teleop command and returns `/odom`
  to ~0 with heading 0 even if the robot was moving before the reset.
- `tb3_slam` builds `/map` and `map -> odom`; the committed map
  [`tb3_slam/maps/tb3_world.yaml`](tb3_slam/maps/tb3_world.yaml) covers the
  6 x 6 m arena at 0.05 m/cell (120 x 119) with straight walls and all four
  obstacles.
- Cross-route drive (19 m, two centre lines of the arena): no
  `cmd_vel_guard` blocks, fused `/odom` ended within ~0.06 m of Gazebo ground
  truth (~1.2 m error for the raw DiffDrive pose), and the SLAM map stayed
  sharp for the whole run.
- Nav2 lifecycle nodes all reach `active`; `NavigateToPose` from the spawn to
  `(2.0, 2.0)` routes around `box_1` and finishes `SUCCEEDED` in ~9 s with 0
  recoveries. Calling `/reset_robot` while Nav2 is running returns `/odom` to
  ~0, re-seeds AMCL at the origin (`map -> odom` near identity), and a follow-up
  goal still finishes `SUCCEEDED`.
- `tb3_web` serves the dashboard on `:8000`, rosbridge on `:9090` and both
  MJPEG streams (`/camera/image_raw` at ~30 Hz and `/spectator/image_raw` at
  ~10 Hz from the Gazebo arena view) on `:8080` in the same headless stack.
  Browser messages receive the 120 x 119 map, `/tf` pose, Nav2 action feedback
  and `/reset_robot` response. In a headless Chromium test the dashboard
  connected, showed `Live` map, camera and Gazebo panels in the Map+Camera /
  Gazebo / controls layout, orbit/pan/zoom controls moved the Gazebo camera
  through `/world/tb3_world/set_pose` and Reset view restored the initial
  frame, sent a map-click goal to `(1.5, 0)` to `Goal reached`, drove the
  robot with teleop (keyboard) and reset it back to the origin with
  `/reset_robot` (details in [`tb3_web/README.md`](tb3_web/README.md)).

## Performance on WSL2

WSL2 exposes the Windows GPU through `/dev/dxg`, but Mesa does **not** pick its
`d3d12` driver on its own. Out of the box GL reports `llvmpipe` and every pixel
of Gazebo, RViz and the Waffle Pi sensors is rasterized on the CPU:

```text
GL_RENDERER: llvmpipe (LLVM 22.1.2, 256 bits)
MESA-EGL: warning: egl: failed to create dri2 screen
```

Forcing the driver is enough (`MESA_LOADER_DRIVER_OVERRIDE=d3d12
GALLIUM_DRIVER=d3d12`), and then the same probe reports the real GPU:

```text
GL_RENDERER: D3D12 (AMD Radeon RX 6600 XT)
```

`sim.launch.py` does this automatically when `/dev/dxg` exists (`gpu:=true`,
the default on WSL2; pass `gpu:=false` to force the software path). If the
driver cannot start, Mesa silently falls back to `llvmpipe`, so the detection
is safe. Measured on this machine (headless, camera + LiDAR + IMU bridged):

| Renderer | gz-sim CPU | `/scan` | RTF |
|---|---|---|---|
| `llvmpipe` (before) | ~152% of one core | 9.9 Hz | 0.99 |
| `D3D12` GPU | ~42% of one core | 10.0 Hz | 1.00 |

With GUI + RViz it is ~57% (gz server) + ~77% (gz GUI) + ~28% (RViz) and RTF
stays at 1.00.

The world and bridge are tuned as well, which keeps the CPU cost low even
without a GPU:

- Physics runs at **250 Hz (4 ms steps)** instead of Gazebo's 1000 Hz default.
  A diff-drive robot on flat ground does not need 1 ms steps; measured gz-sim
  CPU went from ~88% to ~49% of one core with `/scan` still at 10 Hz.
- The sun does not cast shadows (`cast_shadows=false`), which is a per-pixel
  cost the SLAM map never shows.
- The camera bridge is optional (`camera:=true` by default). The 640x480 @
  30 Hz stream costs about as much as everything else together on software
  rendering (~152% vs ~66% of one core), so `slam.launch.py` and the headless
  Makefile targets pass `camera:=false`.
- Nothing else is removed: the model stays the stock ROBOTIS Waffle Pi.

If everything still feels slow, drop the windows:

```bash
make sim-headless    # no Gazebo GUI
make slam-headless   # no Gazebo GUI and no RViz
```

If the WSLg compositor itself crashes (Weston/X connection lost, `rviz2` exit
code `-6`, Gazebo `XIO fatal error`), no window-based launch will stay up.
Use the headless stack with the browser dashboard instead:

```bash
make web             # then open http://localhost:8000 in Windows
```

To verify the GPU path yourself:

```bash
make gpu    # prints the renderer with and without the d3d12 driver
```

or, directly:

```bash
sudo apt install mesa-utils
MESA_LOADER_DRIVER_OVERRIDE=d3d12 GALLIUM_DRIVER=d3d12 \
  glxinfo -B | grep -E "OpenGL vendor|OpenGL renderer"
```

## Next

- `tb3_autonomy`: C++ frontier explorer using the `/map` occupancy grid.

## License

MIT — see [LICENSE](LICENSE). The TurtleBot3 description, meshes, worlds and
model SDF remain under their own licenses in the `turtlebot3_gazebo` package
(ROBOTIS / Apache-2.0).
