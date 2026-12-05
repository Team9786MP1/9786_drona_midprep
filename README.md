# Synchronized Multi-Drone Swarm Execution

Inter IIT Tech Meet 15.0, Drona Aviation problem statement. Four Pluto drones fly coordinated formations ( a line and a
rotating circle ) in an indoor arena. Their positions come from one overhead camera reading an ArUco tag on each drone.
A laptop runs the swarm stack in Docker ( ROS 2 ) and drives each drone over Wi-Fi.

## What is in this repository

| Folder | What it is for | Start here |
|---|---|---|
| [`hardware/`](hardware/README.md) | The code that flies the **real four-drone swarm**: camera localization, formation control, safety, the drone link, logging and reports. Runs in one Docker container | [`hardware/README.md`](hardware/README.md) |
| [`firmware/`](firmware/README.md) | **MagisV2 3.9.1**, the flight-controller firmware on every drone. The swarm keeps its attitude / altitude control, take-off, landing and failsafe | [`firmware/README.md`](firmware/README.md) |
| [`simulation/`](simulation/README.md) | The **Gazebo simulation** of the swarm ( ROS 2 Jazzy, 2-10 drones ), with simulated camera tracking, plus a fast point-mass simulator | [`simulation/README.md`](simulation/README.md) |

```mermaid
flowchart LR
    CAM["Overhead camera"] --> HW["hardware/<br/>Docker: localization, mission,<br/>controller, safety, drone bridge"]
    HW -->|"Wi-Fi, MSP over TCP"| FW["firmware/<br/>MagisV2 3.9.1 on each Pluto"]
    SIM["simulation/<br/>Gazebo: same mission, controller<br/>and safety logic"] -.->|"rehearses"| HW
```

## Platforms: two different ROS / Ubuntu versions

| Folder | OS | ROS 2 | Simulator | How it runs |
|---|---|---|---|---|
| `hardware/` | Ubuntu **22.04** ( inside Docker, `ros:humble-ros-base-jammy` ) | **Humble** | none | Docker on any host ( tested: Windows 11 + Docker Desktop ). Nothing ROS is installed on the host |
| `simulation/` | Ubuntu **24.04** ( native ) | **Jazzy** | Gazebo Harmonic | `colcon build` on the machine itself |
| `firmware/` | any | none | none | `arm-none-eabi` GCC / PlutoIDE, flashed to each drone |

Set up the simulation on Ubuntu 24.04 with ROS 2 Jazzy, and run the hardware stack through its Docker image; do not
mix the two on one ROS install.

## How the swarm works

1. **Localization.** A camera above the arena sees an ArUco tag on every drone. The tag id is the drone's identity; its
   position comes from `solvePnP` and a Kalman filter, in an arena frame fixed by four floor tags.
2. **Formation.** The mission plans each drone's target: take-off, stabilize, move into formation, then Task 1 ( the
   line, with a wave travelling along it sideways ) or Task 2 ( the rotating circle with a vertical wave ); wave ±0.10 m,
   period 10 s. Slots on the circle are assigned to keep paths apart.
3. **Control and drift correction.** Each drone gets its own velocity command from its own position error; the drone
   bridge turns it into stick inputs with an integral term that removes steady drift, using the heading measured from
   the drone's tag.
4. **Safety.** Measured separation ( fly apart and land under 0.35 m ), arena box, height limit, tracking loss,
   telemetry, battery and flight time are checked every cycle; any failure lands the swarm with the firmware's LAND.
5. **Logging.** Every run is saved with its configuration, 20 Hz samples, events, a report and graphs. Real flight runs
   are in [`hardware/evidence/`](hardware/evidence/README.md), with videos: two drones flying one full turn of the
   circle and holding the line, three drones in the line formation.

The drone link keeps Drona's MSP protocol but not Drona's `pluto_ros2_package` / PlutoControl library, which is written
for one drone per process at a fixed address and resends the last sticks indefinitely; the reasons are in
[`hardware/README.md`](hardware/README.md#drone-link-why-not-dronas-pluto_ros2_package--plutocontrol). Drona's package is
included unmodified in `simulation/src/pluto_ros2_package`.

**Swarm size.** The hardware stack is configured and tested for up to four drones. Scaling to 5-10 drones is shown in
simulation only ( `num_drones:=2..10` ).

## Quick start ( hardware )

```powershell
cd hardware
docker build -t swarm-airlink:test .
python scripts\preflight.py config\hardware.yaml
docker run -d --rm --init --name swarm-airlink -p 8080:8080 -v "${PWD}/config:/config:ro" -v "${PWD}/results:/data" -e AIRLINK_CONFIG=/config/hardware.yaml -e AIRLINK_LINKS=1 -e AIRLINK_ENABLE_FLIGHT=1 swarm-airlink:test
python scripts\direct_camera.py --camera <N> --backend msmf
```

**Prebuilt image.** Instead of `docker build`, download `swarm-airlink.tar` ( with its `.sha256` ) from the
[`submission-2026-12-05` release](https://github.com/invincible-cs1/Swarm/releases/tag/submission-2026-12-05) and load it; it is the same stack built from this repository
( commit `83ae454`, linux/amd64 ) and is tagged `swarm-airlink:2026-11-16`, so use that tag in place of `swarm-airlink:test`:

```powershell
Get-FileHash swarm-airlink.tar -Algorithm SHA256        # compare with swarm-airlink.tar.sha256
docker load -i swarm-airlink.tar
```

Then open http://localhost:8080: flight buttons, live drone status ( link, battery, attitude ) and live charts with
PNG / CSV / run-report export on one page. Network, tags, calibration and the flight procedure are in
[`hardware/README.md`](hardware/README.md) section 3.

The same in a few commands, with the drones' IPs found by MAC address ( [`hardware/docs/EVALUATION_COMMANDS.md`](hardware/docs/EVALUATION_COMMANDS.md) ):

```powershell
cd hardware
python scripts\swarm_ctl.py setup --base config\hardware.yaml --drones 4 --mission line
python scripts\swarm_ctl.py start
python scripts\swarm_ctl.py camera --camera <N>        # second window
python scripts\swarm_ctl.py report                     # after touchdown
```

## Quick start ( simulation )

```bash
cd simulation
source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco
```

## Hardware used

| Item | Value |
|---|---|
| Drones | 4 x Pluto 1.2 / Primus V5, MagisV2 3.9.1 |
| Camera | One overhead USB webcam, 1280 x 720 at 30 fps, lens 3.22 m above the floor ( tested ) |
| Arena | 3 m x 3 m, floor tags 10-13 at the corners |
| Tags | ArUco `DICT_4X4_50`, 100 mm; d1 = 0, d2 = 1, d3 = 6, d4 = 3 |
| Host | Windows 11 laptop, Docker Desktop, Windows Mobile Hotspot ( 2.4 GHz ) |


Refer the internal Directory readme files for running the simulation and the hardware swarm
