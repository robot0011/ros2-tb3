# tb3_slam

2D LiDAR SLAM for the TurtleBot3 Waffle Pi simulation using
`slam_toolbox` (online async). Builds an occupancy grid from `/scan` and
publishes `map -> odom`.

Frames (from the stock Waffle Pi model): `map -> odom -> base_footprint ->
base_link -> base_scan` and `base_link -> camera_rgb_frame`.

## Files

- `launch/slam.launch.py` — includes `tb3_sim` (RViz off), then slam_toolbox
  and a SLAM RViz layout
- `config/mapper_params_online_async.yaml` — tuned for the small world and the
  LDS-01 range (0.12-3.5 m)
- `rviz/slam.rviz` — fixed frame `map`, Map, LaserScan, RobotModel
- `maps/` — saved maps (use `nav2_map_server map_saver_cli` from the workspace)

## Launch

```bash
ros2 launch tb3_slam slam.launch.py
ros2 launch tb3_slam slam.launch.py gui:=false rviz:=false
```

Arguments: `use_sim_time`, `rviz` (default true), `slam_params_file`.

## Save a map

```bash
ros2 run nav2_map_server map_saver_cli -f src/ros2-tb3-autonomy/tb3_slam/maps/tb3_world -t /map
```

## Known behaviour

- With software rendering `/scan` is ~7 Hz instead of the 10 Hz target; SLAM
  handles this fine.
- Wheel odometry still slips if the robot is pushed into a wall, which is why
  `tb3_sim` ships `cmd_vel_guard` and teleop should go through `/cmd_vel_raw`.
- The first seconds after launch may produce a map of 100-ish cells; it grows
  as the robot drives.
