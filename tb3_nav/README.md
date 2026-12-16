# tb3_nav

Nav2 bringup for the stock **TurtleBot3 Waffle Pi** in `tb3_world`. It localizes
with AMCL on the saved SLAM map from `tb3_slam`, plans with NavFn and drives
with Regulated Pure Pursuit. This package is parameters + launch + a small
reset helper, not a fork of Nav2.

## Files

- `launch/nav.launch.py` — includes `tb3_sim` (without its RViz), launches
  `map_server`, `amcl`, `planner_server`, `controller_server`, `behavior_server`,
  `bt_navigator`, `lifecycle_manager_navigation`, `reset_localization.py` and an
  optional RViz layout
- `config/nav2_params.yaml` — AMCL, local/global costmaps (0.05 m cells,
  0.22 m robot radius, 0.55 m inflation), NavFn planner, Regulated Pure
  Pursuit controller, behaviors and BT navigator
- `rviz/nav.rviz` — trimmed Nav2 layout: map, robot model, laser scan, AMCL
  particles, global/local costmaps and plans, Navigation 2 panel, `SetInitialPose`
  tool and `GoalTool`
- `scripts/reset_localization.py` — listens for `/robot_reset` (emitted by
  `tb3_sim` after pressing `r` or calling `/reset_robot`) and republishes
  `/initialpose` at the spawn pose after the new robot is up, so AMCL does not
  stay at its old map pose
- `scripts/send_goal.py` — small action client to send a `NavigateToPose` goal
  by `(x, y, yaw)` without typing a long YAML action argument

For a browser alternative to RViz, see [`tb3_web`](../tb3_web): it runs this
package headless with `camera:=true` and exposes the map, click-to-goal, teleop
and reset on `http://localhost:8000`.

## Launch

```bash
ros2 launch tb3_nav nav.launch.py
ros2 launch tb3_nav nav.launch.py gui:=false rviz:=false   # headless
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `use_sim_time` | `true` | use Gazebo `/clock` |
| `map` | `tb3_slam/maps/tb3_world.yaml` | map yaml AMCL localizes on and NavFn plans through |
| `params_file` | `tb3_nav/config/nav2_params.yaml` | Nav2 parameters |
| `sim` | `true` | also launch `tb3_sim` (`false` to attach to an existing sim) |
| `gui` | `true` | Gazebo GUI when `sim:=true` |
| `camera` | `false` | bridge `/camera/image_raw` (set `true` for the web dashboard) |
| `rviz` | `true` | start RViz with `nav.rviz` |
| `autostart` | `true` | configure and activate Nav2 lifecycle nodes automatically |

`nav.launch.py` leaves the optional camera bridge off by default: Nav2 only
needs `/scan`, `/odom` and `/clock`, and the camera is the most expensive
sensor on software rendering. Pass `camera:=true` when using the web dashboard
or `tb3_web`'s headless stack (`make web`).

## Sending goals

With the stack running:

```bash
ros2 run tb3_nav send_goal.py 2.0 2.0            # x y (metres), yaw defaults to 0
ros2 run tb3_nav send_goal.py 2.0 2.0 1.57       # x y yaw (radians)
ros2 run tb3_nav send_goal.py 2.0 2.0 --timeout 60
```

Or use the raw Nav2 action:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}}" --feedback
```

Or the Makefile shortcuts from the repo root:

```bash
make nav
make nav-headless
make goal GOAL_X=2.0 GOAL_Y=2.0
make goal GOAL_X=2.0 GOAL_Y=2.0 GOAL_YAW=1.57
```

In RViz use the **Navigation 2** panel's `Nav2 Goal` tool, or `2D Pose Estimate`
to correct AMCL manually. The saved map puts the spawn pose at `(0, 0, 0)` facing
+x, and AMCL's `set_initial_pose: true` + `initial_pose` parameters start there
without any manual estimate.

## TF and command flow

```text
map --(AMCL)--> odom --(odom_fusion)--> base_footprint --(robot_state_publisher)--> base_link --> base_scan

Nav2 controller / behaviors
        |  /cmd_vel_nav  (plain geometry_msgs/msg/Twist)
        v
   cmd_vel_guard  <-- teleop /cmd_vel_raw
        |  front-LiDAR obstacle gate (stop forward motion < 0.30 m)
        v
     /cmd_vel -> ros_gz_bridge -> DiffDrive
```

Nav2 defaults to `TwistStamped` on Lyrical, so `controller_server` and
`behavior_server` set `enable_stamped_cmd_vel: false`; their `cmd_vel` output is
remapped to `/cmd_vel_nav` and consumed by `tb3_sim`'s `cmd_vel_guard` as plain
`geometry_msgs/msg/Twist`. While Nav2 commands keep arriving the guard forwards
them (with the LiDAR gate); when they stop for more than `nav_timeout` (0.5 s)
it outputs zero instead of falling back to an old teleop command. Pressing `r`
or calling `/reset_robot` clears both latched sources in the guard and
`reset_localization.py` re-seeds AMCL at the spawn pose.

## Parameters that matter on Waffle Pi

- **AMCL**: 500–2000 particles, likelihood-field laser model, 60 beams, update
  every 0.1 m / 0.1 rad, `set_initial_pose: true` with `initial_pose` at the
  origin (`always_reset_initial_pose: false`).
- **Costmaps**: 0.05 m resolution, `robot_radius: 0.22`, inflation 0.55 m;
  global frame `map`, local rolling window `odom` (3 x 3 m); static layer from
  `/map`, obstacle layer from `/scan`.
- **Planner**: `NavfnPlanner` with A* (`use_astar: true`), tolerance 0.25 m.
- **Controller**: `RegulatedPurePursuitController`, `max_linear_vel: 0.22`,
  `min_linear_vel: 0.05`, rotate-to-heading enabled, lookahead 0.50 m.
- **Goal checker**: 0.20 m xy tolerance, 0.25 rad yaw tolerance, 0.25 m progress
  radius.

## Reset helper

`reset_localization.py` subscribes to `/robot_reset` and publishes
`PoseWithCovarianceStamped` on `/initialpose` (frame `map`, spawn pose from
parameters `spawn_x`, `spawn_y`, `spawn_yaw`; zero at the origin) after a short
delay. `tb3_sim`'s `odom_fusion` also resets its fused pose to the spawn pose
and drops pre-reset `/odom_wheel` samples, so the fresh `odom -> base_footprint`
TF and AMCL's new `map -> odom` agree immediately after respawn. You may see
one `[amcl] Failed to transform initial pose in time` warning right after the
reset: TF samples arrive at physics rate, so AMCL's lookup timestamp can be a
few milliseconds ahead of the newest TF. The fallback identity is correct at
rest and the seed pose is still applied.

## Verification

Tested headless on the saved arena map:

- All six lifecycle nodes (`map_server`, `amcl`, `planner_server`,
  `controller_server`, `behavior_server`, `bt_navigator`) reach `active`.
- From spawn `(0, 0)` to `(2.0, 2.0)` around `box_1`: `NavigateToPose` returns
  `SUCCEEDED` in ~9 s with 0 recoveries; `/odom` and `/amcl_pose` track.
- With Nav2 running, `/reset_robot` respawns the robot, `/odom` returns to ~0,
  AMCL is re-seeded to the origin (`map -> odom` near identity), and another
  `NavigateToPose` goal completes with `SUCCEEDED`.
- RViz parses `rviz/nav.rviz` without config errors and creates the map,
  global/local costmap displays and Navigation 2 panel; the only GL log line is
  RViz's own `indexed_8bit_image` shader link message on Mesa, harmless.
