# Swarm dashboard

A browser dashboard served by a ROS 2 node (`dashboard_server`). It needs no
extra packages: Python stdlib HTTP, numpy and python3-opencv, which the
workspace already depends on.

## One-click flight (recommended)

```bash
bash scripts/swarm_dashboard.sh          # then open http://localhost:8080
```

1. **Launch the swarm:** pick the number of drones (2 to 10) and the localization, keep
   "Start Line wave, then circle automatically" ticked, press **Launch N drones**.
2. **Mission:** nothing to press. Once every drone is tracked and ready (about 3 s of
   continuous readiness), the dashboard starts "Line wave, then circle" by itself: take-off,
   travelling wave along the line (Task 1), move to the ring, rotating ring with a vertical
   wave (Task 2). The phase strip shows where the mission is. **Land** ends the flight.
3. **Formation:** radius, amplitude, line-wave time and period sliders.

If the safety mode shows `HOLD` with "position data late ... hovering", the computer was
busy for a moment. The swarm hovers and continues by itself; nothing has to be pressed. This
tolerance exists in simulation only (`timing_tolerance`, `loss_grace` of the launch file; up
to 3 s of hover). If it lasts longer the swarm lands; the banner then names the drones and,
when the camera was too slow, says so. Automatic start waits for at least 5 camera frames
per simulated second.

Export CSV also holds the camera estimate, localization error (camera - ground truth) and
target of every drone, for both architectures; see [LOCALIZATION_ERROR.md](LOCALIZATION_ERROR.md).

Localization choices: *Gazebo truth* (fastest, any swarm size, the one to use on a laptop),
*Camera markers* (colour caps, four drones), *ArUco + Lenovo FHD WC* and *WhyCon + Lenovo FHD WC* (the hardware
rehearsal with tags or with rings; pick a simulation speed, 0.25× or lower on a laptop without
a GPU, or tracking is lost and the swarm lands).

**Camera marker switch (ArUco | WhyCon).** Under the launch settings. Before launching it only
picks the method. While a marker rehearsal runs from this page, choosing the other marker asks
for confirmation and restarts Gazebo with it; drones, camera, pads and flight stay the same.
When the swarm was launched from a terminal, it shows the command to run instead.

**Localization error table.** Camera estimate against Gazebo ground truth for every drone above
15 cm with a valid estimate: samples, RMS horizontal, RMS height, mean height offset, RMS 3D,
95 % and max 3D, and the last 10 s. One row per method, kept while the page is open (Clear
empties it), so ArUco and WhyCon can be compared run against run. The CSV export has a
`vision` column with the method.

The page is laid out in sections: launch, mission and formation at the top; live view (arena
top and side views, and eight live charts: altitude, speed, vertical speed, roll, pitch, yaw,
x and y, all drones on each, 30/60/120 s window); cameras; one card per drone; separation and
pairwise collision check; system status topics.

## What it shows

| Panel | Source |
|---|---|
| Three Gazebo camera feeds (any `sensor_msgs/Image` topic can be picked per panel) | `/arena/rgbd/image`, `/vision/debug/image`, `/vision/depth/debug_image` |
| Per drone x, y, z, vx, vy, vz, speed | `/gazebo/drone_N/odom` (twist rotated body to world) |
| Per drone roll, pitch, yaw and body rates | `/gazebo/drone_N/odom` orientation and angular twist |
| Per drone estimated position and error against Gazebo truth | `/swarm/estimated_state` |
| Per drone collision level, nearest neighbour, closest predicted distance, time to closest | `/swarm/collision_status` (six pairs reduced to one row per drone) |
| Pairwise table, minimum separation trend | `/swarm/collision_status` |
| Mission, onboard landing, truth localization, safety, vision localization | `/swarm/mission_status`, `/swarm/onboard_landing_status`, `/swarm/truth_localization_status`, `/swarm/safety_status`, `/vision/localization_status` |
| Top view and side view with 10 s trails | odometry and estimate |
| Eight live charts (z, speed, vz, roll, pitch, yaw, x, y) | odometry, recorded by the page while it is open |
| Mission phase strip | `/swarm/mission_status` |
| Automatic start status | the dashboard's own supervisor |

Buttons call the same services as the CLI:

| Button | Service |
|---|---|
| Line wave, then circle (Task 1 → Task 2) | `/mission/select_line_circle_wave` |
| Task 2: circle + Z wave | `/mission/select_circle {data: true}` |
| Task 1: line + wave | `/mission/select_circle {data: false}` |
| Hold | `/mission/stop` |
| Land | `/mission/land` |
| Reset vision IDs | `/vision/reset_ids` |

"Export CSV" downloads the telemetry the page has buffered (up to about 10 minutes).

## Swarm size and formation

See [VARIABLE_SWARM.md](VARIABLE_SWARM.md). In short: `bash scripts/swarm_dashboard.sh`
lets the page launch Gazebo with 2 to 10 drones, and the Formation sliders change the
ring radius, wave amplitude and wave period through ROS parameters on `/swarm_mission`.

## Run

The indoor launch now starts the dashboard by default:

```bash
set +u
cd ~/plutox_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=truth performance_mode:=cpu opencv_window:=false spacing_scale:=0.8
```

Open http://localhost:8080. Use `dashboard_port:=8090` to change the port or
`dashboard:=false` to leave it out.

To attach to an already running swarm from another terminal:

```bash
ros2 launch drona_swarm dashboard.launch.py port:=8080
```

From another machine on the same network, use `http://<ubuntu-ip>:8080`.

