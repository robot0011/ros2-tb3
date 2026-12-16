# tb3_web

Browser dashboard and bridge for the TurtleBot3 Waffle Pi simulation:
`rosbridge_server` exposes ROS 2 over WebSocket, `web_video_server` streams
the robot camera and a live, movable Gazebo spectator view as MJPEG, and a
tiny stdlib HTTP server serves the built dashboard from `web/`. It is the GUI
replacement for headless/WSL setups where Gazebo and RViz windows are
unavailable or unstable.

## Files

- `launch/web.launch.py` — starts `rosbridge_websocket`, `rosapi`,
  `web_video_server`, the `spectator_bridge` (`ros_gz_bridge/parameter_bridge`
  for `/spectator/image_raw` using
  [`tb3_sim/config/ros_gz_bridge_spectator.yaml`](../tb3_sim/config/ros_gz_bridge_spectator.yaml)),
  the `spectator_pose_bridge` (bridges the Gazebo `/world/tb3_world/set_pose`
  service as `ros_gz_interfaces/srv/SetEntityPose` so the dashboard can move
  the spectator camera) and the static dashboard server (use when sim/Nav2 is
  already running)
- `launch/web_nav.launch.py` — convenience full stack: includes `tb3_nav`
  headless with `camera:=true` (`gui:=false rviz:=false`) and `web.launch.py`
- `scripts/web_server.py` — static HTTP server for the installed dashboard
- `../web/` — React + Vite + roslibjs dashboard source; `../web/dist/` is the
  committed production build installed by colcon

## Quick start

From the repo root, one command starts headless Nav2 + camera + the web
services:

```bash
make web
# same as:
ros2 launch tb3_web web_nav.launch.py
```

Then open the dashboard in any browser, including a Windows browser talking to
WSL2 (no X/Wayland/WSLg needed):

```text
http://localhost:8000
```

Browsers inside or outside WSL that reach the forwarded ports use the same
URL. The dashboard derives the rosbridge URL (`ws://<hostname>:9090`) and MJPEG
base (`http://<hostname>:8080`) from the page hostname.

If the stack is already running separately:

```bash
# terminal 1: headless Nav2 with camera
ros2 launch tb3_nav nav.launch.py gui:=false rviz:=false camera:=true
# terminal 2: web bridge only
ros2 launch tb3_web web.launch.py
```

To reach the dashboard from another machine on a trusted LAN, bind all
interfaces:

```bash
ros2 launch tb3_web web_nav.launch.py host:=0.0.0.0
# browse to http://<wsl-or-host-ip>:8000
```

`host` defaults to `127.0.0.1`. rosbridge has **no authentication**: exposing
port 9090 on `0.0.0.0` lets any client publish topics and call services/actions
on the ROS graph. Only do that on an isolated/trusted network.

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `host` | `127.0.0.1` | bind address for rosbridge, `web_video_server` and dashboard |
| `rosbridge_port` | `9090` | WebSocket port |
| `video_port` | `8080` | `web_video_server` HTTP port |
| `web_port` | `8000` | dashboard static server port |

`web_nav.launch.py` additionally accepts `camera` (`true`), `map` and
`params_file` and passes them through to `tb3_nav`.

## Layout

The dashboard stacks three rows: **Map left + Camera right** on top, the
**Gazebo environment** spectator view spanning the full width beneath them,
and the **controls** (Teleop + Navigation/reset) at the bottom. Narrow screens
collapse each row to a single column.

## Dashboard features

- **Live map** — subscribes to `/map` (`nav_msgs/OccupancyGrid`) over
  rosbridge and draws the same saved arena map used by AMCL/Nav2, plus the
  current `/plan`.
- **Robot pose** — composes `map -> odom` (AMCL) and
  `odom -> base_footprint` (`odom_fusion`) from `/tf`; `/amcl_pose` is a
  fallback. The pose indicator is an oriented robot marker in the map frame.
- **Click-to-goal** — click anywhere on the map to send a Nav2
  `NavigateToPose` goal in the `map` frame (goal yaw points from the robot
  toward the click). The panel shows action status, distance remaining,
  recoveries, Cancel goal and quick test goals.
- **Reset robot** — calls `/reset_robot` (`std_srvs/srv/Trigger`), respawning
  the robot and re-seeding AMCL through the existing `tb3_sim`/`tb3_nav`
  reset flow. The guard clears teleop/Nav2 and the map panel clears `/plan`.
- **Teleop** — hold the D-pad or `WASD`/arrow keys to publish
  `geometry_msgs/Twist` on `/cmd_vel_raw`; `Space` or the stop button sends
  zero. Starting teleop cancels an active Nav2 goal. The command goes through
  `cmd_vel_guard`'s LiDAR obstacle gate as usual.
- **Camera** — MJPEG `<img>` from
  `http://<host>:8080/stream?topic=/camera/image_raw`, top right next to the
  map. Requires the camera bridge (`camera:=true`, on by default in
  `web_nav.launch.py`/`make web`). The panel shows a retry hint when the
  stream is absent.
- **Gazebo environment** — MJPEG `<img>` from
  `http://<host>:8080/stream?topic=/spectator/image_raw` showing the live
  `tb3_world` arena from the `spectator_camera` model in `tb3_world.world`.
  The view is adjustable directly in the panel: drag to orbit, Shift-drag or
  right-drag to pan, wheel or `+`/`-` to zoom, with **Reset view** and **Top
  view** presets. Controls call `/world/tb3_world/set_pose`
  (`ros_gz_interfaces/srv/SetEntityPose`) over rosbridge to move the
  `spectator_camera` model; `web.launch.py` starts `spectator_pose_bridge` to
  expose that Gazebo service. `spectator_bridge` also keeps the sensor
  rendering only while the dashboard stack runs and is subscribed. The panel
  shows a retry hint if no Gazebo stack is running and a status message if the
  pose service is unavailable.

Map data, `/scan`, odom and TF stay server-side; the browser only receives the
topics it displays. Query parameters `?rosbridge=ws://host:port` and
`?video=http://host:port` override the derived endpoints (useful behind port
forwarding).

```text
browser (map, goals, teleop)            http://localhost:8000  static dashboard
        | WebSocket ws://...:9090                   |
        v                                           v
  rosbridge_websocket + rosapi            /map /tf /amcl_pose /plan
        |                                 /cmd_vel_raw -> cmd_vel_guard
        |                    /navigate_to_pose (Action) -> Nav2
        |                    /reset_robot (Service) -> reset_on_key/reset_localization

browser <img> http://...:8080/stream?topic=/camera/image_raw
        |            http://...:8080/stream?topic=/spectator/image_raw
        v
  web_video_server <-- /camera/image_raw (ros_gz_bridge, camera:=true)
        ^          <-- /spectator/image_raw (spectator_bridge, gz spectator_camera)

browser SetEntityPose /world/tb3_world/set_pose -> rosbridge
        -> spectator_pose_bridge -> gz /world/tb3_world/set_pose
        -> moves spectator_camera
```

## Frontend build

`web/dist/` is committed so `colcon build --packages-select tb3_web` works
without Node. Only rebuild after editing `web/src/` (Node 20+ and npm):

```bash
cd web
npm install
npm run build
# or from the repo root (rebuilds dist, then rebuild the ROS package)
make web-build
```

The Vite build is relative (`base: './'`) so the same assets work at any mount
path; `web/package-lock.json` pins the frontend dependencies. `web/` itself is
ignored by colcon via `web/COLCON_IGNORE`.

## Install

```bash
sudo apt install ros-lyrical-rosbridge-suite ros-lyrical-web-video-server
```

`tb3_web/package.xml` declares `rosbridge_server`, `rosapi`,
`web_video_server`, `ros_gz_bridge`, `ros_gz_interfaces`, `tb3_sim`,
`tb3_slam` and `tb3_nav` as exec dependencies.

## Verification

Tested on the headless stack (`gui:=false rviz:=false camera:=true`) with a
headless Chromium browser:

- all HTTP/WS endpoints respond: dashboard `:8000` (200 HTML/JS), rosbridge
  `:9090`, MJPEG camera stream `:8080/stream?topic=/camera/image_raw`
  returning `multipart/x-mixed-replace` at ~30 Hz and the Gazebo stream
  `:8080/stream?topic=/spectator/image_raw` at ~10 Hz (1280 x 720 frames);
  both decode in the browser and show `Live`
- the rendered page orders the panels as requested: Map and Camera share the
  top row (Map left, Camera right), the Gazebo environment view spans the
  width below them, and Teleop + Navigation controls sit at the bottom
- Gazebo view controls: drag-orbit, Shift-drag pan, wheel zoom and Top view
  each change the streamed frame through `/world/tb3_world/set_pose` over
  rosbridge; Reset view returns to the initial camera pose and reproduces the
  starting frame exactly (0.0 mean pixel difference)
- browser message path over rosbridge: `/map` arrives as a 120 x 119
  `OccupancyGrid` at 0.05 m/cell, `/amcl_pose` and `/tf` deliver pose, and
  `NavigateToPose` feedback reports `distance_remaining` and
  `number_of_recoveries`; `/reset_robot` returns `{success: true, ...}`
- dashboard interaction: clicking the map at ~`(1.5, 0)` reports
  `Navigating` -> `Goal reached` with 0 recoveries, holding the teleop forward
  button moves the pose, and Reset robot returns pose to ~`(0, 0)` with notice
  `Respawning waffle_pi`; no page/console errors
- the production dashboard bundle is served from `web/dist` and reconnects to
  rosbridge automatically if the bridge restarts
