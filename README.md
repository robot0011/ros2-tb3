# ros2-tb3

Autonomy stack for the **TurtleBot3 Waffle Pi** in Gazebo Sim (gz sim) on ROS 2.
Instead of a hand-rolled URDF this repo uses the stock `turtlebot3_gazebo`
Waffle Pi model, so the same description and parameters apply to the real
robot.

## Packages

| Package | What it does |
|---|---|
| [`tb3_sim`](tb3_sim) | Gazebo Sim world with in-GUI teleop, ros_gz bridge, `r`-key respawn and `cmd_vel_guard` safety gate |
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

## Architecture

```text
Teleop GUI / teleop_twist_keyboard
        |  /cmd_vel_raw  (gz.msgs.Twist)
        v
   ros_gz_bridge  --->  cmd_vel_guard  --->  /cmd_vel  (ROS)
                             ^                  |
                             | /scan            v
                                             ros_gz_bridge
                                                  |
                                                  v
                               TurtleBot3 Waffle Pi (DiffDrive plugin)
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

### World

`tb3_sim/worlds/tb3_world.world` is a simple 6 x 6 m walled arena with four
obstacles (two boxes and two cylinders) and a local sun/ground plane, so the
SLAM map stays readable and launch works offline. World name is `tb3_world`
(matching the bridge service names for remove/create). The Gazebo `Teleop`
and `KeyPublisher` GUI plugins are included, publishing to `/cmd_vel_raw` and
`/keyboard/keypress`.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | Gazebo Teleop GUI -> ROS (through bridge) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `cmd_vel_guard` / external -> Gazebo DiffDrive |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo -> ROS |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo -> ROS (LDS-01, frame `base_scan`) |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo -> ROS |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo -> ROS (frame `camera_rgb_frame`) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo -> ROS |
| `/tf`, `/joint_states`, `/clock` | standard | Gazebo / `robot_state_publisher` -> ROS |

## Verification

- TurtleBot3 Waffle Pi spawns in `tb3_world`, `/odom` starts at 0.
- `/scan` arrives at ~7 Hz with software rendering (10 Hz target rate).
- `/cmd_vel_raw` -> guard -> `/cmd_vel` -> robot moves (`odom x` increases).
- Forward motion is blocked with guard log `Obstacle at 0.28 m: forward motion blocked`,
  odometry freezes (no wheel spin).
- `ros2 service call /reset_robot std_srvs/srv/Trigger "{}"` returns
  `Respawning waffle_pi` and `/odom` goes back to ~0.
- `tb3_slam` builds `/map` (111x103 cells on a short drive) and publishes
  `map -> odom`.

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
