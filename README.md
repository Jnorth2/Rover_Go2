# Rover_Go2

ROS 2 + Zenoh bridge for the Unitree Go2 robot, enabling wireless topic access
from a groundstation laptop via a Zenoh router-to-router link.

## Architecture

```
Go2 firmware (bare CycloneDDS)
  -> [go2-relay.service]         # makes Go2 topics visible as ROS2 nodes
  -> [zenoh-bridge.service]      # bridges ROS2 topics to Zenoh
  -> Jetson Zenoh router (:7447)
  -> (network link)
  -> Groundstation Zenoh router  (connects to Jetson, listens on :7447)
  -> Groundstation ROS2 nodes    (rmw_zenoh_cpp -> localhost:7447)
```

The Go2's firmware publishes topics as bare DDS without ROS2 discovery info
(`ros_discovery_info`). `zenoh-bridge-ros2dds` only bridges proper ROS2 nodes,
so `go2-relay.service` subscribes to the Go2 topics via CycloneDDS and
republishes them as a normal ROS2 node. The bridge then discovers and routes
those publishers over Zenoh.

## GO2 Setup
The go2 is jailbroken and updated to 1.11. SSH can be achieved for wired connections as specified below:
```bash
ssh root@192.168.123.161
```

## Jetson Orin setup

### Prerequisites

- ROS 2 Jazzy at `/opt/ros/jazzy`
- `unitree_ws` built at `/home/northjar/unitree_ws` (provides `unitree_go`,
  `unitree_api`, `unitree_hg` message types)
- `ros-jazzy-rmw-cyclonedds-cpp` and `ros-jazzy-rmw-zenoh-cpp` installed
- `zenoh-bridge-ros2dds` binary at `/usr/local/bin/zenoh-bridge-ros2dds`

### Install the Orin services

From the repo root, copy configs and services to the Jetson:

```bash
sudo install -d -m 0755 /etc/zenoh

# Zenoh configs
sudo install -m 0644 orin_systemd/router.json5   /etc/zenoh/router.json5
sudo install -m 0644 orin_systemd/bridge.json5   /etc/zenoh/bridge.json5
sudo install -m 0644 orin_systemd/cyclonedds.xml /etc/zenoh/cyclonedds.xml

# Relay script
sudo install -m 0755 orin_systemd/go2_relay.py   /etc/zenoh/go2_relay.py

# Systemd units
sudo install -m 0644 orin_systemd/zenoh-router.service  /etc/systemd/system/
sudo install -m 0644 orin_systemd/zenoh-bridge.service  /etc/systemd/system/
sudo install -m 0644 orin_systemd/go2-relay.service     /etc/systemd/system/

sudo systemctl daemon-reload
sudo systemctl enable --now zenoh-router.service
sudo systemctl enable --now zenoh-bridge.service
sudo systemctl enable --now go2-relay.service
```

### Check status

```bash
systemctl status zenoh-router.service zenoh-bridge.service go2-relay.service
journalctl -u zenoh-router.service -u zenoh-bridge.service -u go2-relay.service -f
```

The `go2-relay` log should show lines like:
```
Relaying /sportmodestate [SportModeState]
Relaying /lowstate [LowState]
...
```

The `zenoh-bridge` log should then show routes being created for those topics:
```
Discovered ROS Node /go2_relay
Route Publisher (ROS:/sportmodestate -> Zenoh:sportmodestate) created
```

### After editing configs

```bash
sudo install -m 0644 orin_systemd/bridge.json5 /etc/zenoh/bridge.json5
sudo install -m 0755 orin_systemd/go2_relay.py /etc/zenoh/go2_relay.py
sudo systemctl restart zenoh-bridge.service go2-relay.service
```

### Disable and remove

```bash
sudo systemctl disable --now zenoh-router.service zenoh-bridge.service go2-relay.service
sudo rm /etc/systemd/system/zenoh-router.service
sudo rm /etc/systemd/system/zenoh-bridge.service
sudo rm /etc/systemd/system/go2-relay.service
sudo rm /etc/zenoh/go2_relay.py
sudo systemctl daemon-reload
```

## Joystick control (PS4 / DualSense)

A PlayStation controller connected to the groundstation drives the Go2 over the
existing Zenoh ROS2 link.

```
Groundstation joy_node  →  /joy  →  (Zenoh)  →  Orin go2_joy_teleop  →  /api/sport/request
                                     Nav2  →  /cmd_vel  ↗
```

### Controller mapping

| Input | Action |
|-------|--------|
| Left stick — up / down | Forward / backward |
| Left stick — left / right | Strafe left / right |
| Right stick — left / right | Turn left / right |
| Right stick — up / down | Tilt body (look up / down) |
| **□ Square** | Toggle sit / stand |
| **△ Triangle** | Allow / block Nav2 `/cmd_vel` |

### Running joystick control

**Groundstation** — plug in the controller, then:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/jn2-alt/Rover_Go2/groundstation/launch/joy_launch.py
```

**Orin** — in a sourced workspace terminal:

```bash
ros2 launch go2_control go2_joy_launch.py
```

Both sides must see each other's topics (Zenoh routers running, sourced with
`rmw_zenoh_cpp`).

### Tuning

All limits and axis assignments are ROS2 parameters. Override at launch:

```bash
ros2 launch go2_control go2_joy_launch.py max_linear:=1.2 max_angular:=1.5
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `axis_vx` | `1` | Axis index for forward / backward |
| `axis_vy` | `0` | Axis index for strafe |
| `axis_vyaw` | `2` | Axis index for yaw (turn) |
| `axis_pitch` | `3` | Axis index for body pitch |
| `btn_sit_stand` | `2` | Button index for sit / stand toggle |
| `btn_nav_toggle` | `3` | Button index for allowing / blocking Nav2 |
| `nav_enabled` | `true` | Whether Nav2 may drive at startup |
| `max_linear` | `0.8` | Max linear speed (m/s), joystick and Nav2 |
| `max_angular` | `1.0` | Max yaw rate (rad/s), joystick and Nav2 |
| `max_pitch` | `0.3` | Body pitch at full stick (rad) |
| `deadzone` | `0.08` | Stick deadzone |
| `joy_timeout` | `0.5` | `/joy` older than this (s) counts as sticks centred |
| `cmd_vel_timeout` | `0.5` | `/cmd_vel` older than this (s) is ignored |
| `nav_min_linear` | `0.15` | Nav2 walking speeds below this (m/s) are raised to it |
| `nav_min_angular` | `0.3` | Nav2 turn-in-place rates below this (rad/s) are raised to it |
| `nav_deadband_linear` | `0.03` | Nav2 speeds below this (m/s) are treated as stop |
| `nav_deadband_angular` | `0.05` | Nav2 yaw rates below this (rad/s) are treated as stop |

Axis indices follow the `joy_linux` driver defaults for DS4 / DualSense.
If your controller maps differently run `ros2 topic echo /joy` and check the
indices while moving each stick.

## Navigation (RTAB-Map + Nav2)

Two launch files bring up everything for mapping and autonomous navigation.

**Go2 / Jetson** — camera, EKF odometry, robot description, RTAB-Map SLAM,
lidar obstacle segmentation, Nav2 and the joystick / `cmd_vel` teleop:

```bash
ros2 launch go2_nav navigation.launch.py
```

**Groundstation** — RViz (map, costmaps, plan, Nav2 panel) and the joystick:

```bash
ros2 launch go2_nav groundstation_navigation.launch.py
```

The camera feed is not part of the groundstation launch; view it with
`groundstation/camera_gstreamer.sh`.

Everything the robot needs runs on the Jetson; the laptop only shows data and sends
commands.

The groundstation launch also serves a **web map** at http://localhost:8080, with a button
for each area prepared by [go2_elevation](src/go2_elevation/README.md). Without internet it
switches to the maps stored by that package's `fetch_map.py`. The robot and its trail
come from localization (TF `map → base_link`). GPS is only used to place the map frame on
the earth: `georef_node.py` on the robot pairs fixes (±0.3 m or better) with the localized
antenna position (`map → gps`) and fits a rotation + offset once the robot has covered
~3 m. Disable the map with `use_map_ui:=false`, or run it alone with
`ros2 run go2_nav go2_map_ui.py`.

#### Routes on the map

1. Wait for "Localized" (drive ~3 m with GPS, `with_gps:=true` on the Jetson).
2. Set the goal: type a GPS point (`44.56726, -123.27433` or `44°34'02.1"N 123°16'27.6"W`)
   or use **Goal on map** and click.
3. Click the map to add waypoints in walking order. Drag a marker to move it, click a
   leg to insert a waypoint, × to remove one.
4. **Go** starts the route, **Stop** halts the robot; Go again continues from the next
   waypoint. The robot must be standing (□) with Nav2 allowed (△), as for any Nav2 goal.

Waypoints are suggestions; only the goal has to be reached. The robot heads straight for
the next waypoint from wherever it is, and moves on once it is within 3 m
(`waypoint_radius`), has gone past it at up to 25 m to the side
(`waypoint_pass_distance`), or Nav2 finds no way to it. If the goal itself is inside an
obstacle, the robot stops at the nearest reachable spot within 3 m (planner `tolerance`
in `nav2_params.yaml`) and the page says how far off it is.

With **Strict waypoints** checked, the robot keeps to the lines between points as far as
obstacles allow and has to get within 1.5 m (`strict_waypoint_radius`) of every waypoint.
If it can't reach one, it stops there and the page says so.

#### Tasks: GPS point, ArUco marker, object (URC)

**Task** above the goal picks what happens at the goal:

| Task | What the robot does | Done when |
|------|---------------------|-----------|
| **GPS point** | Walks the route to the goal | Within 2 m of it ("At the GPS point: 0.4 m from it") |
| **ArUco** | Walks to the goal, turns once on the spot, then walks a spiral out to the search radius + 2 m, looking for the marker. Leave **Marker ID** empty for any marker | Within 1.5 m of the marker |
| **Object** | The same, looking for the object picked under **Object** (or any of them) | Within 1.5 m of the object |

Type the GPS point you were given, pick the task, set **Search radius** (the 5–15 m given
with the point; the page draws it as a green circle) and press **Go**. While it runs the page
draws the search spiral, says what the robot is doing, and puts a ★ where it found the
target. Once it has seen the target 3 times within 3 s, at the same spot (within 1.5 m), it
leaves the spiral and walks to it. Targets seen more than 3 m outside the circle are
ignored. If the spiral ends with nothing found, the task fails and says so.

The ArUco and Object tasks need the camera detector on the robot:
`navigation.launch.py with_gps:=true use_vision:=true` (see
[go2_vision](src/go2_vision/README.md) for building the model on the Jetson). **Camera** on
the page shows what the detector sees, twice a second.

The robot stops 1.5 m from a target to leave room under the 2 m rule for errors in the
detection and in localization. Change it with `ros2 param set /route_follower arrive_distance 1.8`.
The other task settings on the same node are `search_spacing` (3 m between turns of the spiral),
`search_margin` (2 m past the radius), `confirm_count` / `confirm_window` / `cluster_radius`
(3 sightings, 3 s, 1.5 m), `min_confidence` (0.5) and `look_around` (turn on the spot first).

**For GPS points, the 2 m is only as good as the GPS.** The robot gets within about 0.3 m of
where it thinks the point is, but the RTK base surveys its own position in, which can be 1–2 m
off. A base set up on a surveyed point, or with its position typed in, removes that error.

**Slope** shows how steep the ground is as a heat map, from pale yellow (flat) to dark red
(45° and more), to help place waypoints. Small slopes get more of the colours, so a
difference between 2° and 5° shows.
It needs [go2_elevation](src/go2_elevation/README.md) built on the laptop and its terrain
data. It is only a picture: the planner avoids steep ground only
with `use_elevation_prior:=true`, described there. Zoomed out, each pixel shows the steepest
of several spots, so zoom in to judge a path.

**Buildings** shows or hides the buildings on the Terrain and Satellite maps. (The Streets
map has them painted in.) This too only changes the picture, not where the robot goes.

**3D** opens the place you are looking at in 3D: the surveyed ground with the same maps and
slope colours on it, buildings, and the robot with its trail, route and planned path. Drag to
move, right-drag to turn and tilt, scroll to zoom; point at the ground to read its position
and height. It is only for looking; place, start and stop routes on the 2D map. It works
without internet and needs the data from `fetch_map.py`.

Nothing knows about streets, crossings, water or drop-offs, and Nav2 only avoids what
the lidar sees. Even strict waypoints don't keep the robot on a path, since it still
walks around obstacles: where it must not stray, walk
with it and keep the joystick in hand.

The global costmap is a 40 m window that moves with the robot, and Nav2 refuses goals
outside it. So `route_node.py` on the robot walks the route as a chain of `NavigateToPose`
goals at most 16 m ahead (`route_lookahead`). Goals sent from RViz have to be within 20 m
of the robot.

**If the laptop drops out**, the robot stops after 5 s; press Go to continue once it is
back. To let the robot finish its route without the laptop, launch it with
`route_link_timeout:=0`. While the link is down, neither Stop nor the joystick reaches the
robot then, so only do this with someone beside it who can stop it. RTK corrections also
come through the laptop, so the position slowly gets worse without it.

Each run starts a **new map** (`~/.ros/rtabmap.db` is deleted on startup). To keep
mapping into the previous database pass `delete_db_on_start:=false`. The same
default applies to `mapping.launch.py`.

### Driving

1. Press **□** twice (sit, then stand). The teleop only sends motion commands
   after its own stand-up / balance-stand sequence.
2. Drive with the sticks to build some map, or straight away use **Nav2 Goal**
   (or **2D Goal Pose**) in RViz. Goals may be in unexplored (unknown) space, up to
   20 m away.
3. Any stick input overrides Nav2 while held. **△** blocks / re-allows Nav2
   commands entirely (the robot stops when blocked). If `/joy` stops arriving
   (link loss), the sticks count as centred.

### Data flow

```
/utlidar/cloud → cloud_restamp_node → /utlidar/cloud_restamped
    ├→ rtabmap (SLAM) → /map, map→odom TF
    └→ obstacles_detection → /utlidar/obstacles, /utlidar/ground → costmaps, collision_monitor
EKF → /odometry/filtered, odom→base_link TF
controller_server → cmd_vel_nav → velocity_smoother → cmd_vel_smoothed
    → collision_monitor → /cmd_vel → go2_joy_teleop → /api/sport/request (Move)
```

There is no AMCL or map_server: RTAB-Map localizes and its growing `/map` is the
global costmap's static layer. Nav2 starts `nav2_start_delay` (5 s) after the
rest so the TF tree is complete when the costmaps activate.

### Launch arguments (`navigation.launch.py`)

| Argument | Default | Description |
|----------|---------|-------------|
| `delete_db_on_start` | `true` | Fresh RTAB-Map database each run |
| `use_camera` | `true` | D435 driver, RGB-D in RTAB-Map and visual odometry in the EKF |
| `with_gps` | `false` | RTK GPS rover, map ↔ GPS alignment (`/georef`) and GPS routes |
| `route_link_timeout` | `5.0` | Stop a GPS route when the laptop hasn't been heard for this long (s); `0` = finish without it |
| `use_vision` | `false` | Camera detector for the ArUco and Object tasks ([go2_vision](src/go2_vision/README.md)) |
| `vision_model` | `~/yolo/best.engine` | YOLO model for `use_vision`: `.engine` built on the Jetson, `.onnx` or `.pt` |
| `marker_size` | `0.20` | ArUco marker side (m, the black square); check the year's rules |
| `use_elevation_prior` | `false` | Terrain slope from lidar surveys in the global costmap ([go2_elevation](src/go2_elevation/README.md)); needs `with_gps` |
| `params_file` | `go2_nav/config/nav2_params.yaml` | Nav2 parameters |
| `nav2_start_delay` | `5.0` | Seconds before Nav2 starts |
| `lidar_min_range` | `0.5` | Drop lidar returns closer than this to the sensor (m); `0` disables |

Nav2 tuning lives in `src/go2_nav/config/nav2_params.yaml`: MPPI (omni motion
model, 0.5 m/s forward / 0.3 m/s lateral / 1.0 rad/s), footprint, inflation, and
collision monitor.

### Jetson dependencies

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-rtabmap-ros ros-jazzy-geographic-msgs python3-scipy
```

After pulling, rebuild so the new launch and config files are installed:

```bash
colcon build --symlink-install --packages-select go2_control_interface go2_elevation go2_vision go2_nav go2_control
```

For `use_vision`, also `pip install --user --break-system-packages "cuda-bindings==13.2.*"`
(the CUDA version from `nvcc --version`) and the TensorRT engine; see
[go2_vision](src/go2_vision/README.md). Not `cuda-python`: it pulls in NumPy 2, which breaks
OpenCV and cv_bridge.

## Groundstation laptop setup

See [groundstation/README.md](groundstation/README.md) for full instructions.

### Quick start

```bash
# Install ROS2 Jazzy zenoh package if not already present
sudo apt install ros-jazzy-rmw-zenoh-cpp

# Terminal 1 — start groundstation router (connects to Jetson at 192.168.123.99:7447)
cd ~/Rover_Go2/groundstation
./run-zenoh-router.sh

# Terminal 2 — ROS2 commands
source ~/Rover_Go2/groundstation/ros2-local.sh
ros2 daemon stop
ros2 topic list
```

Ensure the laptop has the Unitree message packages built to subscribe to
custom Go2 topics (`unitree_go/msg/SportModeState`, etc.).

## Network

```
Jetson enP8p1s0  192.168.123.99   (Go2 internal Ethernet)
Laptop enx...    192.168.123.100  (direct Ethernet to Go2)
Zenoh port       7447             (TCP, both sides)
```

## Files

### orin_systemd/

| File | Purpose |
|------|---------|
| `router.json5` | Jetson Zenoh router config |
| `bridge.json5` | zenoh-bridge-ros2dds client config |
| `cyclonedds.xml` | CycloneDDS config: interface (enP8p1s0) and room for 100 ROS processes |
| `go2_relay.py` | Relay: bare DDS → ROS2 node |
| `zenoh-router.service` | Systemd unit for the Zenoh router |
| `zenoh-bridge.service` | Systemd unit for zenoh-bridge-ros2dds |
| `go2-relay.service` | Systemd unit for the Go2 relay |

### groundstation/

| File | Purpose |
|------|---------|
| `router.json5` | Groundstation Zenoh router config |
| `client.json5` | Zenoh client config for rmw_zenoh_cpp nodes |
| `zenoh-groundstation-router.service` | Systemd unit for groundstation router |
| `run-zenoh-router.sh` | Manual router launcher |
| `ros2-local.sh` | Sets RMW_IMPLEMENTATION=rmw_zenoh_cpp + ZENOH_ROUTER_CONFIG_URI |
| `launch/joy_launch.py` | Starts joy_node for PS4 / DualSense controller input |

### src/go2_control/

| File | Purpose |
|------|---------|
| `scripts/joy_teleop.py` | Translates `/joy` messages to Go2 sport API commands |
| `launch/go2_joy_launch.py` | Launches `joy_teleop.py` with default parameters |

### src/go2_nav/

| File | Purpose |
|------|---------|
| `launch/navigation.launch.py` | Go2: full stack (mapping + obstacles + Nav2 + teleop) |
| `launch/groundstation_navigation.launch.py` | Groundstation: RViz + joystick |
| `launch/mapping.launch.py` | Go2: camera, EKF, description, RTAB-Map only |
| `launch/groundstation_mapping.launch.py` | Groundstation: RViz for mapping only |
| `scripts/go2_map_ui.py` | Groundstation: web map, shows the robot and sends waypoint routes |
| `web/3d.html`, `web/3d.js` | 3D view of the web map |
| `scripts/georef_node.py` | Go2: how the map frame lies on the earth → `/georef` |
| `scripts/route_node.py` | Go2: walks the routes through Nav2 and runs the search tasks (`/route/...`) |
| `config/nav2_params.yaml` | Nav2 parameters |
| `config/rtabmap_mapping.yaml`, `config/rtabmap_camera.yaml` | RTAB-Map parameters |
| `config/groundstation_navigation.rviz` | RViz layout with Nav2 panel and goal tools |

### src/go2_vision/

See its [README](src/go2_vision/README.md).

| File | Purpose |
|------|---------|
| `scripts/vision_node.py` | Go2: finds URC objects and ArUco markers in the camera images and places them on the map (`/vision/...`) |
| `go2_vision/yolo.py` | Runs the YOLO model with TensorRT, ONNX Runtime or Ultralytics |
| `go2_vision/aruco.py` | ArUco detection and marker position |
| `launch/vision.launch.py` | Starts `vision_node.py`; included by `navigation.launch.py use_vision:=true` |
