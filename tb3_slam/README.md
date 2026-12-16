# tb3_slam

2D LiDAR SLAM for the TurtleBot3 Waffle Pi simulation using
`slam_toolbox` (online async). Builds an occupancy grid from `/scan` and
publishes `map -> odom`.

Frames: `map -> odom -> base_footprint -> base_link -> base_scan` and
`base_link -> camera_rgb_frame`. `tb3_sim`'s `odom_fusion` supplies
`odom -> base_footprint` (wheel twist integrated along the IMU heading) so an
in-place spin no longer smears the map; `slam_toolbox` supplies
`map -> odom`.

## Files

- `launch/slam.launch.py` — includes `tb3_sim` (RViz off), then slam_toolbox
  and a SLAM RViz layout
- `config/mapper_params_online_async.yaml` — tuned for the small world and the
  LDS-01 range (0.12-3.5 m)
- `rviz/slam.rviz` — fixed frame `map`, Map, LaserScan, RobotModel
- `maps/` — saved maps: `tb3_world.yaml` + `tb3_world.pgm` (120 x 119 cells at
  0.05 m/cell)

## Saved map

![Saved 2D SLAM map](../docs/media/slam_map.png)

![SLAM map building while the robot drives](../docs/media/slam_build.gif)

## Launch

```bash
ros2 launch tb3_slam slam.launch.py
ros2 launch tb3_slam slam.launch.py gui:=false rviz:=false
```

Arguments: `use_sim_time`, `rviz` (default true), `slam_params_file`.

The included simulation runs with `camera:=false`: SLAM never uses the camera
stream and it is the most expensive sensor on a machine without GPU
acceleration.

## Save a map

With a SLAM session running:

```bash
make map
# or:
ros2 run nav2_map_server map_saver_cli -f src/ros2-tb3/tb3_slam/maps/tb3_world -t /map
```

The committed `maps/tb3_world.yaml` + `.pgm` were recorded after driving the
Waffle Pi out and back along each arena centre line (`(0,0)` to `(2.4,0)`,
`(0,2.4)`, `(0,-2.4)` and `(-2.4,0)`, 19 m total): the walls, both boxes and
both cylinders are mapped cleanly at 0.05 m/cell. To serve it later (e.g. for
Nav2):

```bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=$HOME/ros2_ws/src/ros2-tb3/tb3_slam/maps/tb3_world.yaml
```

## Known behaviour

- `/scan` runs at 10 Hz with the 250 Hz world, the camera bridge off and GPU
  rendering on (the `gpu` argument of `tb3_sim` defaults to the `d3d12` driver
  on WSL2). With `llvmpipe` software rendering it drops to ~8 Hz; SLAM handles
  either.
- Raw wheel odometry still slips if the robot is pushed into a wall or spins,
  which is why `tb3_sim` ships `cmd_vel_guard` (obstacle gate) and
  `odom_fusion` (IMU heading). Teleop should go through `/cmd_vel_raw`.
- `check_min_dist_and_heading_precisely` is enabled so slam_toolbox adds a
  node on in-place rotation too. With the default (`false`) it only checks
  translation, so a spin keeps reusing the first scan and the map appears
  frozen or smeared.
- The first seconds after launch may produce a map of 100-ish cells; it grows
  as the robot drives.
