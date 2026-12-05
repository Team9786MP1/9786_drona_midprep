# Acceptance record

Complete this record during deployment and the booked test. Use the masked team identifier and operator role; do not add institute names, personal contact details or identifying host paths to the submission.

| Evidence item | Current status | Evidence to retain |
|---|---|---|
| Regression tests | 57 passed ( `python3 -m pytest -q tests` with `config/hardware.yaml`, 4 December 2026 ); they also run inside every Docker build | Test output and source revision |
| ROS/HTTP smoke test | Runs inside every Docker build ( `scripts/ros_smoke.sh` ) | Build log |
| Docker build | The team image built on the test laptop ( Docker Desktop, Windows 11 ) flew every run in `evidence/`. A build of this repository's `hardware/` folder and its image ID: record here | Build log, image ID ( `docker image inspect swarm-airlink:test --format '{{.Id}}'` ), exported image and its SHA-256 |
| Marker sheets | `docs/markers/drone_markers_100mm.pdf`: ids 0, 1, 6, 3 checked by detection on the rendered pages | Measure the printed 100 mm scale bar |
| Camera calibration and coverage | Lens intrinsics of the test camera at 1280 x 720 in `config/hardware.yaml`; camera pose solved from floor tags 10-13 at every start; coverage check passed in the evidence runs. Independent elevated validation: PENDING | Intrinsics report, floor coordinates, validation positions |
| Drone endpoints and firmware contract | Drones used in the evidence runs reported MagisV2 3.9.1 ( `scripts/pluto_link_check.py` ) | Link-check output per session |
| Axis, takeoff/landing and receiver-loss checks | Recorded as verified by the team for the evidence runs ( readiness flags `true` in each run's `hardware.yaml` ); set again per site | Bench notes per session |
| Physical swarm results | Three run folders in `evidence/` ( two and three drones ), each with video: two drones one full circle turn ( `evidence/2_drone_circle` ) and 27 s holding the line ( `evidence/2_drone_line` ); three drones to the line formation ( `evidence/3_drone_line` ). Each ended in a safety landing, reason recorded; the wave was off. Four-drone line and circle with the wave: PENDING | Complete run folders, video, events |
| Independent localization and drift/recovery evidence | PENDING: no independent reference positions or documented disturbance tests yet | Independently measured reference positions and documented disturbance events |
| Final performance report | PENDING ( PS 9.4 PDF, submitted separately ) | Reviewed report with simulation and physical results clearly distinguished |
| Source rights and third-party notices | Team confirmation required | Existing MIT declarations are accompanied by LICENSE; firmware under GPL v3 ( `../firmware/LICENSE` ); Drona's ROS 2 package unmodified in `../simulation` |

## Session record

- Masked booking/team identifier:
- Source revision and image ID:
- Calibration identifier:
- Firmware/profile identifier:
- Completed task/attempt directories:
- Failed, incomplete or unmeasured tests:
- Remaining limitations and follow-up actions:

Keep personal operator attribution in the organizer's private session record if required, rather than publishing it in this repository.
