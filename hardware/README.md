# Hardware: four-drone swarm on Pluto 1.2 / Primus V5

This folder holds the code that flies **four real Pluto drones** in formation (a line and a rotating circle), using one overhead
camera for positions. Everything runs in one Docker container (ROS 2 Humble) on a laptop. The drones keep their stock flight
controller loop (MagisV2 3.9.1, see `../firmware`) and are driven over Wi-Fi with MSP, like the Pluto app.

| | |
|---|---|
| Drones | 4 x Pluto 1.2 / Primus V5, MagisV2 3.9.1, one 2.4 GHz Wi-Fi network |
| Position source | ArUco tags (`DICT_4X4_50`, 100 mm) on each drone, seen by one overhead camera (tested: Lenovo webcam, 1280 x 720 at 30 fps, lens 3.22 m above the floor) |
| Arena | 3 m x 3 m floor, four floor tags (ids 10-13) at the corners give the camera pose |
| Missions | Task 1: line with a travelling wave along Y ( sideways ). Task 2: rotating circle with a vertical wave. Or Task 1 then Task 2. Wave ±0.10 m, period 10 s |
| Host | Windows 11 laptop with Docker Desktop (as tested), or any Linux host with Docker |

---

## 1. Architecture

```mermaid
flowchart LR
    CAM["Overhead camera<br/>scripts/direct_camera.py (host)<br/>or the browser camera page"] -->|JPEG over HTTP :8080| WEB
    subgraph Container["Docker container: ROS 2 Humble"]
        WEB["airlink_web<br/>frame tickets, dashboard"] -->|/camera/image_raw/compressed| POS
        POS["positioning_adapter<br/>ArUco + solvePnP, camera pose<br/>from floor tags, Kalman filter"] -->|/swarm/estimated_state<br/>/vision/drone_yaw| MIS
        MIS["mission<br/>take-off, line, circle"] -->|/swarm/reference| CTL
        CTL["controller<br/>position + velocity tracking"] -->|/swarm/control_request| SAF
        SAF["safety<br/>separation, arena box,<br/>tracking loss"] -->|/swarm/safe_command| BR
        POS --> SAF
        POS --> BR
        BR["pluto_bridge<br/>velocity to RC, heading,<br/>take-off / land, watchdogs"] --> TR["pluto_transport<br/>MSP v1 over TCP"]
        COL["collision_monitor"]
        LOG["flight_logger<br/>CSV, events, report, plots"]
    end
    TR -->|Wi-Fi, TCP port 23| D["4 x Pluto<br/>MagisV2 3.9.1"]
```

Each control cycle, for every drone separately:

1. **Position.** `positioning_adapter` finds each drone's tag in the image, solves its 3D position with `solvePnP`, moves it
   into the arena frame (camera pose solved at start-up from the four floor tags) and filters it with a constant-velocity
   Kalman filter per axis. The tag id is the drone's identity; the tag's top edge gives its heading.
2. **Reference.** `mission` produces each drone's target position and velocity: take-off (6 s), stabilize (3 s), formation
   transfer (6 s), then the line or the circle (`core.staged_reference`).
3. **Control.** `controller` computes a velocity command per drone: `v = v_ref + kp (p_ref - p) + kd (v_ref - v)`, with speed
   and acceleration limits.
4. **Safety.** `safety` passes the command on, holds, steers back from the arena edge or lands the swarm (section 2).
5. **Drone link.** `pluto_bridge` turns each velocity into roll / pitch / throttle sticks (`VelocityRC`: proportional plus an
   integral term that removes steady drift, tilt limited to 6 degrees), rotated by the heading measured from the drone's
   tag at arming. `pluto_transport` sends MSP RC frames (command 200) and take-off / land (command 217) over one TCP socket
   per drone, with its own deadline, and reads telemetry (attitude, altitude, battery).

The drones fly in the firmware's altitude-hold mode; the throttle stick sets the climb rate. Landing is the firmware's own
LAND command.

### Drone link: why not Drona's `pluto_ros2_package` / PlutoControl

The first version of this stack used Drona's ROS 2 package ( `plutonode`, unmodified, commit c38565b; still in
`../simulation/src/pluto_ros2_package` ). For four drones on MagisV2 3.9.1 it was replaced by `pluto_transport.py`, which
keeps Drona's MSP v1 framing and packet layout ( `Protocol.py` ) and changes only how the link is run:

- **Four drones in one process.** `plutonode` drives one drone at a fixed address ( `192.168.4.1`, the drone's own access
  point ) through a module-level socket, and exits when the drone is unreachable. The earlier path ran one `plutonode`
  process per drone, overrode the address from a wrapper and restarted it on exit. `pluto_transport` opens one socket per
  configured IP inside the bridge, so all four drones share one clock and one safety state. It reconnects a dropped drone
  before flight, and never re-arms a drone whose link dropped in flight.
- **Commands expire.** `plutonode` resends the last RC values every 22 ms for as long as it runs, so a stalled controller
  keeps the last tilt. `pluto_transport` sends a command only until its deadline; after that the bridge lands the drone.
- **3.9.1 message layouts.** `plutonode` reads the battery as one byte ( MSP 110 ); 3.9.1 replies with a 10-byte
  millivolt layout, and its version reply ( MSP 7, five characters ) and its take-off / land command ( MSP 217, two bytes; `plutonode` sends one )
  also differ. The battery
  and version checks need these.
- **Per-drone telemetry ages and faults** feed the safety checks ( stale telemetry, unexpected disarm ).

The full contract is in [`docs/FIRMWARE_CONTRACT.md`](docs/FIRMWARE_CONTRACT.md).

### Where each required part is

| Requirement (PS 9.1) | Files |
|---|---|
| Swarm coordination and formation control | `src/drona_swarm/drona_swarm/core.py` (line layout, circle slots, ring assignment, mission references), `mission.py`, `controller.py` |
| Collision detection | `safety.py`, `safety_math.py` (closest pair, diverge-then-land), `collision_monitor.py`, `hardware_envelope.py` (arena and camera volume) |
| Pre-flight validation | `airlink_core.py` (`validate_config`), `scripts/preflight.py`, `scripts/pluto_link_check.py`, the start-up camera coverage check in `positioning_adapter.py`, the mission's ready checks (all drones tracked, on the ground, armed) |
| External positioning | `positioning_adapter.py`, `vision_localization/`, `airlink_web.py` + `camera_gate.py` (frame intake), `scripts/direct_camera.py` |
| Drift correction | Closed-loop position control on camera positions (`controller.py`), the integral term in `pluto_bridge.py` (`kv_xy`, `ki_xy`), heading from the tag (`arm_yaw_source: vision`), XY hold during take-off |
| Docker, dependencies, configuration | `Dockerfile`, `compose.yaml`, `scripts/entrypoint.sh`, `config/hardware.yaml` |

### File map

```
hardware/
├── Dockerfile, compose.yaml          image: ROS 2 Humble, OpenCV, colcon build, tests run at build time
├── config/hardware.yaml              THE configuration: drones, camera, arena, mission, gains, safety
├── config/fleet.yaml                 the team's drones: ESP name, MAC, tag ( for scripts/swarm_ctl.py )
├── config/*.template.*               templates for observation / reference / disturbance records
├── src/drona_interfaces/msg/         swarm messages (SwarmState, SwarmReference, SwarmCommand, SafetyStatus, ...)
├── src/drona_swarm/
│   ├── launch/hardware.launch.py     starts the nodes below from config/hardware.yaml
│   ├── drona_swarm/
│   │   ├── airlink_web.py            HTTP :8080: dashboard, live flight data, run export, camera intake, flight buttons
│   │   ├── camera_gate.py            one-use capture tickets ( frame age is never understated )
│   │   ├── positioning_adapter.py    ArUco localization, camera pose, coverage check, Kalman filter
│   │   ├── mission.py                mission state machine and references
│   │   ├── core.py                   formation geometry and reference maths ( no ROS )
│   │   ├── controller.py             per-drone position / velocity controller
│   │   ├── safety.py, safety_math.py safety supervisor and its maths
│   │   ├── collision_monitor.py      pairwise distance diagnostics
│   │   ├── hardware_envelope.py      arena box and camera-volume checks
│   │   ├── pluto_bridge.py           velocity -> RC, arming, take-off, landing, watchdogs
│   │   ├── pluto_transport.py        MSP v1 client ( one socket per drone )
│   │   ├── airlink_core.py           config validation and RC maths ( no ROS )
│   │   ├── flight_logger.py          per-run logs; runs the report and plots after landing
│   │   └── gazebo_*, plant.py, ...   simulation-only nodes ( see ../simulation ), not started here
│   ├── vision_localization/          shared tracking / calibration library
│   └── web/airlink.html              the dashboard page ( flight buttons, live drone cards and charts, exports )
├── scripts/
│   ├── swarm_ctl.py                  evaluation command set: drones, IPs by MAC, mission, checks, start / stop, report
│   ├── direct_camera.py              host camera -> container ( Windows / Linux, no browser needed )
│   ├── preflight.py                  configuration check: READY / NOT READY
│   ├── pluto_wifi_setup.py           put a drone on the team Wi-Fi ( MODE 3 )
│   ├── pluto_link_check.py           read-only link, firmware, battery and round-trip check
│   ├── calibrate_intrinsics.py       lens calibration from checkerboard pictures
│   ├── make_markers.py               printable tags
│   ├── flight_report.py, plot_run.py report.txt and graphs of a run, attitude included ( automatic after landing )
│   ├── flight_metrics.py, analyze_results.py, project_mission.py, simulate_baseline.py   analysis tools
│   └── entrypoint.sh, ros_smoke.sh, run_tests.sh, export_image.sh
├── tests/test_airlink.py             57 unit tests ( run during docker build )
├── docs/                             markers, firmware contract, test procedure, results format
├── evidence/                         real flight runs: samples, events, reports, plots, videos ( evidence/README.md )
└── results/                          one folder per run ( not committed )
```

---

## 2. Safety behaviour

| Condition | Response |
|---|---|
| Two drones closer than 0.35 m ( centre to centre, measured ) | The close drones fly apart for 0.6 s at 0.30 m/s, then the whole swarm lands ( `SEPARATION_DIVERGE`, `SEPARATION_LAND` ) |
| A drone heading out of the arena box ( ±1.25 m x ±0.75 m, 0.65 s look-ahead ) | Steer back ( `RECOVERY_XY` ); land if it cannot |
| Measured height above `z_limit` ( 1.25 m ) | Bounded descent back under the limit ( `RECOVERY_DESCEND` ) |
| A drone's tag not seen ( track LOST after 0.35 s ) | That drone flies its learned XY trim for up to 1.0 s ( `flight_vision_grace_s` ); still missing: land the swarm |
| Telemetry older than 1 s, a drone disarming by itself, a drone below 0.15 m after take-off | Land the swarm |
| Battery under 3.70 V ( `min_battery_v` ) | Refuse to start; in flight, land the swarm |
| Flight longer than 60 s | Land |
| Wi-Fi lost for about 2.5 s | The firmware lands the drone by itself |
| **Land all drones** button | Land |

Collision **prediction** ( closest approach of the predicted paths ) is switched off on hardware ( `predict_collisions:
false` ): with 5-10 cm camera noise it landed flights whose drones never came close. `true` restores it.

The 0.65 s look-ahead checks only X and Y on hardware ( `predict_vertical: false` ). On 4 December one camera frame
put a hovering drone at 1.035 m climbing at 0.41 m/s; the look-ahead height ( 1.30 m ) crossed `z_limit` and landed
the swarm. Height is held to `z_limit` by the measured height and its bounded descent instead.

---

## 3. Setup and run

Commands are for **Windows PowerShell** in this folder, as used in testing. On Linux use `$PWD` in place of `${PWD}` and
`python3` in place of `python`.

### 3.1 Requirements

- Docker Desktop ( WSL 2 backend ) with about 5 GB free, or Docker Engine on Linux.
- Python 3 on the host with `pip install opencv-python pyyaml matplotlib pandas` ( camera sender, checks, plots ).
- An overhead USB camera, looking straight down at the arena centre.
- Four Pluto drones flashed with the same MagisV2 3.9.1 build ( `../firmware` ), prop guards, charged batteries ( ≥ 3.70 V ).

### 3.2 Build the image

```powershell
cd hardware
docker build -t swarm-airlink:test .
```

The build compiles the workspace and runs the 57 unit tests and a ROS start-up smoke test; it fails if any of them fails.

### 3.3 Network

1. Start **Windows Mobile Hotspot** on the laptop: band **2.4 GHz**, power saving **off**, name and password without spaces.
2. Once per drone: join the drone's own Wi-Fi from the laptop and store the hotspot in it:
   `python scripts\pluto_wifi_setup.py <hotspot name> <password>`
3. **After every power-up** of a drone ( it returns to MODE 2 ): join its Wi-Fi and run `python scripts\pluto_wifi_setup.py --mode3`.
4. Reconnect the laptop to its own network with the hotspot on. The drones appear in the hotspot's device list
   ( Settings → Network → Mobile hotspot ). The hotspot gives **new IPs on every reconnect**: copy them into
   `config/hardware.yaml` each session ( section 3.5 ).

### 3.4 Tags, floor and camera

- Print `docs/markers/drone_markers_100mm.pdf` at **100 % / Actual size** ( the scale bar must measure 100 mm ):
  d1 = id 0, d2 = id 1, d3 = id 6, d4 = id 3. Mount each tag flat on matte card on top of its drone, **TOP toward the
  nose**, clear of the propellers. Put the black-square side in `marker_size_m` and the tag's height above the floor
  ( drone standing on the floor ) in `marker_height_m` ( tested: 0.100 m and 0.074 m ).
- Floor tags 11, 10, 13, 12 ( same dictionary ) lie flat at the arena corners. Measure each tag **centre** from the arena
  centre ( +X right in the image, +Y up in the image, metres ) into `floor_marker_xyz`, in the order of `floor_marker_ids`
  ( tested: ±1.5 m corners ). All four must be visible when the container starts: the camera pose is solved from them
  ( 20 frames ).
- Camera overhead, looking straight down; lens height in `arena.camera_height_m` and `camera_T`. Lock focus if possible
  and keep the camera, resolution and zoom fixed after calibration. Cover glossy floor areas that reflect lights.
- **Lens calibration** ( once per camera and resolution ): start the preview ( 3.7, without `direct_camera.py` ), press
  **Start camera** and then **Calibration snapshot** on the page 20-30 times with a 9 x 6 inner-corner checkerboard at different places and tilts, move the downloaded pictures
  to `results\calibration\`, then:

  ```powershell
  docker stop swarm-airlink
  docker run --rm --network none -v "${PWD}:/work" swarm-airlink:test python3 /opt/airlink/scripts/calibrate_intrinsics.py --images "/work/results/calibration/*.jpg" --columns 9 --rows 6 --square-m <square side in m> --config /work/config/hardware.yaml --output /work/config/calibrated.yaml
  Copy-Item config\hardware.yaml config\hardware.before-calibration.yaml; Copy-Item config\calibrated.yaml config\hardware.yaml
  ```

  The supplied `camera_matrix` / `distortion` are those of the tested Lenovo webcam at 1280 x 720.

### 3.5 Configuration ( `config/hardware.yaml` )

Set the drone IPs by tag ( replace the four IPs with the hotspot's list ):

```powershell
python -c "import yaml; p='config/hardware.yaml'; c=yaml.safe_load(open(p)); ips={0:'192.168.137.101',1:'192.168.137.102',6:'192.168.137.103',3:'192.168.137.104'}; [d.__setitem__('ip', ips[d['marker_id']]) for d in c['drones'] if d['marker_id'] in ips]; open(p,'w',newline='\n').write(yaml.safe_dump(c,sort_keys=False)); [print('d%d tag %d %s' % (i+1, d['marker_id'], d['ip'])) for i, d in enumerate(c['drones'])]"
```

Main mission settings ( `mission:` ):

| Key | Value | Meaning |
|---|---|---|
| `initial_mission` | `line` | First mission offered |
| `altitude` | 0.80 m | Formation height |
| `spacing_scale` | 0.8 | Line spacing 0.64 m: pads at x = −0.96, −0.32, +0.32, +0.96 m, y = 0 |
| `circle_radius` | 0.43 m | Smallest ring that keeps neighbours 0.60 m apart with four drones |
| `wave_amplitude` | 0.10 m | Wave height: sideways ( Y ) on the line, vertical on the circle ( 0.70-0.90 m ). Required by both tasks; 0 flies them flat |
| `wave_period` | 10 s | One wave cycle; neighbours are a quarter period apart, so the wave travels along the formation |
| `line_wave_sec` | 20 s | Line hold time |
| `mirror_x` | false | `true` mirrors every slot in X if the drones stand in the opposite order |

`readiness:` flags stay `false` until each check is done on the day: `calibration_verified` ( positions match a tape
measure within about 3 cm, a covered tag goes invalid ), `firmware_verified` ( link check shows 3.9.1 ),
`axis_signs_verified` ( props off, Pluto app: pitch forward speeds up the rear motors, roll right the left motors ),
`failsafe_verified` ( props off: closing the app spins the motors down after about 2.5 s ). Flight is refused until all four
are `true`. They are `false` in this repository on purpose: they record checks of one camera set-up and one set of drones
on one day, so they are set again at every new site. The test runs in `evidence/` were flown with all four `true` ( see the
`hardware.yaml` copied into each run ).

With these settings the pre-flight geometry check passes ( `python scripts\preflight.py config\hardware.yaml --structural`
prints `PASS` ); along the planned paths the closest pair is 0.64 m on the line and 0.44 m on the circle, and the height
stays between 0.70 and 0.90 m.

### 3.6 Checks

Faster on the day: `scripts/swarm_ctl.py` does sections 3.5-3.7 and the logs in a few commands ( drones and their
IPs found by MAC, mission settings, checks, start / stop, report ); see [`docs/EVALUATION_COMMANDS.md`](docs/EVALUATION_COMMANDS.md).
The manual commands:

```powershell
python scripts\preflight.py config\hardware.yaml
1..10 | ForEach-Object { python scripts\pluto_link_check.py 192.168.137.101 192.168.137.102 192.168.137.103 192.168.137.104 | Select-String "round trip" }
```

`preflight.py` must print `PASS`. The link check must show all four drones with firmware 3.9.1, battery ≥ 3.70 V and a
worst round trip well under 500 ms.

### 3.7 Start

```powershell
docker stop swarm-airlink 2>$null
docker run -d --rm --init --name swarm-airlink -p 8080:8080 -v "${PWD}/config:/config:ro" -v "${PWD}/results:/data" -e AIRLINK_CONFIG=/config/hardware.yaml -e AIRLINK_LINKS=1 -e AIRLINK_ENABLE_FLIGHT=1 swarm-airlink:test
python scripts\direct_camera.py --list
python scripts\direct_camera.py --camera <N> --backend msmf
```

- `AIRLINK_LINKS=0 AIRLINK_ENABLE_FLIGHT=0` gives a camera-only preview; `AIRLINK_LINKS=1 AIRLINK_ENABLE_FLIGHT=0` adds
  telemetry without flight.
- `--list` saves `camera_index_N.jpg` for each camera; use the arena camera's N. `direct_camera.py` sends frames to the
  container ( Docker Desktop cannot see a USB camera ). Do not also press **Start camera** on the page: two senders are
  refused. On Linux the page's **Start camera** can be used instead.
- Open **http://localhost:8080**. Wait for: floor calibration done, all four drones green ( tracked ), fresh telemetry,
  and `ready; awaiting explicit mission start` under **Flight status**.
- The **Live flight** panel on the same page shows each drone's link, firmware, battery, attitude, position and
  tag tracking, and live charts of the trajectory ( with the reference ), position, velocity, roll / pitch / yaw and
  battery. Each chart saves as PNG; **Export live CSV** saves the data shown; after touchdown **Download run report +
  plots ( zip )** gives the run's report, `plots/` and logs.

### 3.8 Fly

1. Place the drones on the line: d1 ( tag 0 ) at x = −0.96 m, d2 ( tag 1 ) at −0.32 m, d3 ( tag 6 ) at +0.32 m,
   d4 ( tag 3 ) at +0.96 m, y = 0, noses toward +X. On the page, each drone's arrow must point along its real nose.
2. Arena clear, one operator at **Land all drones**, one spotter.
3. Press **Start line wave**, **Start circle wave** or **Start line → circle**. Nothing arms before this.
4. End with **Land all drones**. Stop the camera sender ( Ctrl+C ) and the container only after all drones are on the
   floor and disarmed. Restart the container for the next flight ( an emergency landing is latched ).

### 3.9 Results

Each start of the container creates `results\hardware_<UTC time>_<id>\`:

| File | Content |
|---|---|
| `samples.csv` | 20 Hz per drone: reference, estimate, error, requested / sent command, tag validity, telemetry, separation |
| `events.csv` | Mission phases, safety modes, landing reasons, link events |
| `hardware.yaml`, `source_manifest.json` | The configuration and software used for the run |
| `topics.jsonl`, `camera_frames.csv` | Raw ROS messages, camera frame timing |
| `report.txt` | Written after landing: timeline, landing reason, per-drone drift, tag detection, battery, closest pair |
| `plots\` | Written after landing: position, velocity, error, acceleration, separation, top view, `summary.csv` |

Latest run:

```powershell
$run = (Get-ChildItem results -Directory -Filter "hardware_*" | Sort-Object LastWriteTime | Select-Object -Last 1).Name
type results\$run\report.txt
start results\$run\plots
```

If a run has no report or plots ( container stopped early ): `python scripts\flight_report.py results\$run` and
`python scripts\plot_run.py results\$run`. `python scripts\project_mission.py results\$run --drones 2 4` predicts the same
mission for other swarm sizes from that run's measured error ( labelled as a prediction ).

---

## 4. Tuning reference

| Group | Keys ( tested values ) |
|---|---|
| Controller | `kp_xy` 1.2, `kd_xy` 0.4, `kp_z` 1.0, `kd_z` 0.3, max horizontal speed 0.3 m/s |
| Bridge | `kv_xy` 2.0, `ki_xy` 0.6, `max_tilt_deg` 6, `max_climb_mps` 0.3, `max_descent_mps` 0.25, `takeoff_settle_sec` 5 |
| Camera | `flight_vision_grace_s` 1.0 ( a drone whose tag is missed keeps its XY trim for up to 1 s ), `telemetry_max_age_s` 1.0, `min_marker_px` 18 |
| Safety | `collision.land_distance` 0.35, `diverge_sec` 0.6, `diverge_speed` 0.30, arena box ±1.25 x ±0.75 m, `z_limit` 1.25 m |

Gains are shared by all drones. `config/hardware.yaml` is copied into every run folder, so each result records the
values it flew with.

## 5. Field-test notes and limitations

- Tested in a 3 m x 3 m arena with two, three and four drones ( 1-4 December 2026 ); selected runs and their videos
  are in [`evidence/`](evidence/README.md). Two drones flew one full turn of the circle ( 25.7 s at
  `circle_omega` 0.3 rad/s, 0.15-0.17 m RMS horizontal error ) and held the line for 27 s ( 0.12-0.13 m ); three drones
  reached the line formation. Those runs flew without the wave; the wave ( 0.10 m ) is on in this configuration for both
  tasks. Every run ended in a safety landing ( tag missed too long, separation, arena edge, a drone losing height ).
- The circle turns at `mission.circle_omega` ( 0.3 rad/s here: one turn in 23 s; the code default 0.2 takes 33 s ).
- With 0.64 m between neighbours and 0.1-0.15 m position error, two neighbours can come within the 0.35 m separation
  limit; a larger `spacing_scale` or `circle_radius` gives more margin where the camera view allows.
- Landing is the firmware's LAND: XY is not held while descending, so drones can drift 0.3-0.6 m on the way down.
- A drone that loses lift ( worn propeller or motor ) cannot be held by the controller; it is caught by the
  minimum-height check and the swarm lands.
- Wi-Fi stalls of 1-2 s on a busy hotspot are normal; keep the laptop close to the arena with power saving off.
