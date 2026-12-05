# Simulation: the swarm in Gazebo

This folder is a ROS 2 colcon workspace that flies the swarm in **Gazebo Harmonic** under **ROS 2 Jazzy**. It runs the
mission, controller and safety code the hardware stack is built on, on simulated Pluto drones in an indoor arena.
Position comes from a simulated overhead Lenovo FHD WC ( placeholder 70° lens, not the calibrated Lenovo lens ) reading one **ArUco tag** per drone,
from **WhyCon rings** under the same camera, or, for debugging, from Gazebo's ground truth. The swarm can fly
in two architectures: **central** (one controller and safety gate fly every drone) or **hybrid** (one agent per drone,
peer to peer).

| | |
|---|---|
| Missions | Task 1: line with a travelling wave. Task 2: rotating circle with a vertical wave. Or Task 1 then Task 2 |
| Position source ( `vision_mode` ) | `aruco`: ArUco tag id = drone, seen by a simulated Lenovo FHD WC through the same `positioning_adapter` node as on hardware. `whycon`: WhyCon rings under the same camera, drones identified on their pads. `truth`: Gazebo poses ( no camera ). `opencv`: older colour caps on an RGB-D camera ( 4 drones ) |
| Architecture ( `architecture` ) | `central` ( default ): mission → controller → safety → bridge. `hybrid`: one `drone_agent` per drone flies its own slot of a shared mission plan, shares its state with the other agents and agrees with them on HOLD / LAND ( [docs/HYBRID.md](docs/HYBRID.md) ) |
| Swarm size | 4 by default; 2 to 10 in `truth`, `aruco` and `whycon` modes. With a camera and other than 4 drones the flight follows `config/sim_swarm.yaml` ( see below ) |
| Drone model | `models/plutox_drone_N.sdf`: Pluto-sized quadrotor driven by velocity commands; independent on-board landing from simulated IMU and barometer |
| Also included | `simulation.launch.py`: a light point-mass simulator ( no Gazebo ) with camera noise, dropouts, wind and latency |

The hardware stack that flies the real drones is in [`../hardware`](../hardware/README.md) ( ROS 2 Humble, Docker ). It grew
out of this workspace and was changed for the real drones. This workspace still holds its own earlier hardware path
( `hardware.launch.py`, `Dockerfile`, `AIRLINK_README.md` ); use `../hardware` for real drones.

---

## 1. Architecture

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic"]
        W["worlds/indoor_rgbd_arena.sdf<br/>arena, lights, cameras"]
        M["models/plutox_drone_1..N.sdf<br/>ArUco tag or WhyCon ring on top"]
    end
    GZ <-->|"ros_gz parameter_bridge"| B(( ))
    B -->|overhead Lenovo FHD WC image| POS["positioning_adapter<br/>(vision_mode:=aruco / whycon)"]
    B -->|model poses| TRU["gazebo_truth / truth_localization<br/>(vision_mode:=truth)"]
    POS --> EST["/swarm/estimated_state"]
    TRU --> EST
    EST --> MIS["mission<br/>(coordinator)"]
    subgraph C["architecture:=central"]
        CTL["controller"] --> SAF["safety"]
    end
    subgraph H["architecture:=hybrid"]
        AG["drone_agent x N<br/>peer to peer: PeerState"]
    end
    MIS -->|/swarm/reference| CTL
    MIS -->|MissionPlan + heartbeat| AG
    EST --> SAF
    EST --> AG
    SAF -->|/swarm/safe_command| GC["gazebo_command<br/>+ onboard_landing"]
    AG -->|AgentCommand| GC
    GC -->|body velocity commands| B
    DASH["dashboard_server<br/>http://localhost:8080"] -.->|start, land, launch| MIS
```

- `indoor_rgbd.launch.py` is the main entry. It builds an N-drone world with the chosen marker on every drone
  ( `world_builder.py`, written to `~/.ros/drona_generated/` ), includes `gazebo.launch.py` ( Gazebo, bridges and the
  swarm nodes ), and adds `positioning_adapter` in `aruco` / `whycon` mode and the dashboard.
- In `aruco` / `whycon` mode the camera pose, marker size, flight area, altitude, ring radius and spacing come from a
  configuration file. With 4 drones it is `src/drona_swarm/config/hardware.yaml`, so the simulated flight rehearses the
  real 4-drone flight ( 0.58 m ring, camera view sized for it ). With any other count it is
  `src/drona_swarm/config/sim_swarm.yaml`: camera 5.35 m up covering the whole ±1.26 m arena, 200 mm tags or rings,
  ring radius and spacing the defaults for the swarm size ( `hardware.yaml`'s fixed 0.58 m ring would put 6 to 10 drones
  under the minimum separation, and the mission node refuses it ).
- In the hybrid architecture the formation reference is a pure function of time and the start positions, so every agent
  computes the same plan and takes its own slot; the mission node only coordinates and is not needed once the drones fly.
  Position still comes only from the camera: if the camera is lost, every agent lands, as in central mode.
- `gazebo_command` turns velocity commands into Gazebo body commands. `onboard_landing` is an independent landing path
  that uses only the simulated IMU and barometer, so a landing still works when the position source fails.

### File map

```
simulation/
├── src/drona_interfaces/            swarm messages ( + MissionPlan, PeerState, AgentCommand for the hybrid architecture )
├── src/drona_swarm/
│   ├── launch/
│   │   ├── indoor_rgbd.launch.py    main entry: Gazebo + swarm + position source + dashboard
│   │   ├── gazebo.launch.py         Gazebo world, ros_gz bridges, swarm nodes ( central or hybrid )
│   │   ├── simulation.launch.py     point-mass simulator, no Gazebo
│   │   ├── dashboard.launch.py      dashboard only ( launches the simulation from the browser )
│   │   └── hardware.launch.py       earlier hardware path ( superseded by ../hardware )
│   ├── drona_swarm/
│   │   ├── core.py                  formation geometry, references, dynamics maths
│   │   ├── mission.py, controller.py, safety.py, safety_math.py, collision_monitor.py
│   │   ├── drone_agent.py, hybrid_core.py, peer_links.py   hybrid architecture
│   │   ├── positioning_adapter.py   ArUco / WhyCon localization
│   │   ├── gazebo_command.py, onboard_landing.py, gazebo_truth.py, truth_localization.py
│   │   ├── rgbd_nodes.py, gazebo_rgbd_vision.py, external_vision*.py   RGB-D colour-cap tracking ( opencv mode )
│   │   ├── plant.py, camera.py, localization.py   point-mass simulator, synthetic camera
│   │   ├── world_builder.py         N-drone world with tags or rings, bridge files
│   │   ├── dashboard_server.py, dashboard_core.py, monitor.py, flight_logger.py
│   │   └── pluto_bridge.py          earlier hardware bridge
│   ├── worlds/, models/             arena worlds; Pluto models
│   ├── config/                      bridges, camera views, RViz, hardware.yaml for aruco / whycon mode
│   ├── vision_localization/         CV library: tracking filter, WhyCon ( opencv mode )
│   └── web/dashboard.html           dashboard page
├── src/pluto_ros2_package/          Drona's ROS 2 package
├── scripts/                         check_workspace.sh, swarm_dashboard.sh, log and localization-error tools, hardware_tests/
└── docs/                            HYBRID.md, LOCALIZATION_ERROR.md, DASHBOARD.md, VARIABLE_SWARM.md, HARDWARE.md, REFERENCE.md
```

---

## 2. Requirements and build

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12.

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-tf2-ros \
    ros-jazzy-message-filters python3-opencv python3-numpy python3-scipy python3-yaml

cd simulation
bash scripts/check_workspace.sh          # must end with: RESULT: complete
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Run `colcon build` in the `simulation/` folder ( the workspace root ), never inside `src/`.

---

## 3. Run

Every terminal first: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`

**From the dashboard ( easiest ):**

```bash
GZ_IP=127.0.0.1 GZ_PARTITION=drona_local \
  bash scripts/swarm_dashboard.sh          # then open http://localhost:8080
```

Pick the number of drones, the **Localization** ( Gazebo truth, ArUco + Lenovo FHD WC, WhyCon + Lenovo FHD WC ), the **Architecture**
( Centralized or Hybrid ) and press **Launch N drones**. With the automatic start ticked, the dashboard starts
"Line wave, then circle" once every drone is ready and the camera delivers at least 5 frames per simulated second.
**Land** ends the flight. Live charts show altitude, speed, vertical speed, attitude and position; the *Localization
error* table compares the camera estimate with Gazebo's truth.

**From terminals:**

```bash
# Terminal 1: Gazebo and the swarm
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco                     # ArUco rehearsal, 4 drones
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco num_drones:=6       # ArUco, 2-10 drones
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=whycon                    # WhyCon rings
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=truth num_drones:=6       # Gazebo poses, 2-10 drones
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco architecture:=hybrid

# Terminal 2: missions, one at a time
ros2 service call /mission/select_line_circle_wave std_srvs/srv/Trigger '{}'     # Task 1 then Task 2
ros2 service call /mission/select_circle std_srvs/srv/SetBool '{data: false}'   # Task 1 only
ros2 service call /mission/select_circle std_srvs/srv/SetBool '{data: true}'    # Task 2 only
ros2 service call /mission/land std_srvs/srv/Trigger '{}'                       # land
```

Wait for `TRACKING` ( or "Truth localization: valid" ) and `ONBOARD_READY` on the dashboard before starting a mission.

| Option | Meaning |
|---|---|
| `num_drones:=N` | 2 to 10 ( `opencv`: 4 only ) |
| `architecture:=central\|hybrid` | Who flies the drones ( default `central` ) |
| `on_peer_loss:=land\|hold\|continue`, `on_coordinator_loss:=continue\|hold\|land`, `coordinator_grace:=15.0` | Hybrid policies ( simulation only ) |
| `sim_speed:=0.25` | Slower than real time, for computers that cannot render the camera in time ( `aruco` / `whycon` ) |
| `headless:=true`, `perspective_camera:=false`, `performance_mode:=cpu` | Lighter: no Gazebo window, one camera less, lighter world |
| `timing_tolerance:=3.0`, `loss_grace:=3.0` | Simulation only: freshness limits widened 3x, up to 3 s hover on late data. `1.0` and `0.0` give the strict hardware limits |
| `hardware_config:=/path/file.yaml` | Fly the arena and mission of another configuration in `aruco` / `whycon` mode ( default: `config/hardware.yaml` for 4 drones, `config/sim_swarm.yaml` otherwise ) |
| `dashboard:=false` | No dashboard |

**ArUco or WhyCon.** Both use the same camera, pads, flight and `positioning_adapter`; only the marker changes ( switch
with the dashboard's **Camera marker** buttons, which restart Gazebo ). An ArUco tag gives identity and heading at any
time; a WhyCon ring gives neither, so drones are identified on their pads and then followed by their tracks.

**If the drones land right after take-off in `aruco` / `whycon` mode** ( "Emergency landing: vision lost" ), the
computer is not rendering the camera fast enough: Gazebo's clock runs on while frames are skipped. The banner and the
*Vision localization* card show the camera rate. Stop and relaunch slower and lighter:

```bash
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco \
    sim_speed:=0.25 perspective_camera:=false performance_mode:=cpu headless:=true
```

Use `sim_speed:=0.1` if it still happens. The flight is the same, only slower to watch.

**Point-mass simulator ( no Gazebo, fast ):**

```bash
ros2 launch drona_swarm simulation.launch.py mission:=circle camera_noise:=0.012 wind:=true
```

---

## 4. Localization error and comparisons

Localization error is the camera estimate ( `/swarm/estimated_state` ) minus the drone's true position in Gazebo at the
moment the frame was taken; it is measured the same way in both architectures. Full method:
[docs/LOCALIZATION_ERROR.md](docs/LOCALIZATION_ERROR.md).

```bash
# Dashboard: fly, then Export CSV ( one file per method ), then
python3 scripts/dash_analyze.py aruco.csv whycon.csv                 # ArUco against WhyCon

# Or record directly while Gazebo runs, then analyse
python3 scripts/loc_logger.py ~/drona_logs/localization.csv
python3 scripts/loc_analyze.py ~/drona_logs/localization.csv         # tables + <input>_error.png

# Central against hybrid, from flight_logger runs
python3 scripts/compare_logs.py ~/drona_logs/compare/central ~/drona_logs/compare/hybrid
```

---

## 5. Checks ( no ROS or Gazebo needed )

```bash
bash scripts/check_workspace.sh                        # are all files in place?
bash scripts/hardware_tests/run_all.sh "$PWD"          # about 12 minutes
python3 scripts/test_dashboard_offline.py
python3 -m pytest -q src/drona_swarm/vision_localization/test_whycon.py
```

`run_all.sh` uses a stand-in for ROS ( `fakeros.py` ) and runs the real nodes: the bridge maths, `positioning_adapter`
against rendered camera images, the launch files, ArUco and WhyCon simulation set-ups, the late-data limits, the hybrid
architecture with the coordinator, an agent, a drone link and the camera failing in flight, the dashboard's
localization-error export, the `plutonode` wrapper, whole flights with the drawn camera in the loop ( ArUco, then
WhyCon ) and closed-loop flights against a simulated Pluto built from the MagisV2 source.
`scripts/hardware_tests/compare_architectures.py` flies central and hybrid through the same faults side by side.

---


## 6. Simulation and hardware: differences

| | Simulation | Hardware ( `../hardware` ) |
|---|---|---|
| ROS 2 | Jazzy, native | Humble, in Docker |
| Camera | Rendered in Gazebo, read through ros_gz | Real webcam, frames sent over HTTP to the container |
| Drone | Gazebo model, velocity commands | Pluto with MagisV2, RC sticks over MSP, firmware altitude hold |
| Architecture | Central or hybrid | Central |
| Late data | Freshness limits widened 3x and up to 3 s hover on late data ( `timing_tolerance`, `loss_grace` ) | Strict: tag lost for 0.5 s lands the swarm |
| Separation | Predicted closest approach, hold then land | Measured gap under 0.35 m: fly apart, then land |

---

