# Implementation and requirement mapping

| Requirement / source | Implementation |
|---|---|
| Complete Docker application | `hardware/Dockerfile`, `hardware/compose.yaml`, `hardware/scripts/entrypoint.sh` ( build from the `hardware/` folder ) |
| Browser webcam, HTTP frame delivery, mapped port 8080 | web/airlink.html, airlink_web.py, camera_gate.py |
| One overhead camera; tested arena 3 m x 3 m with the lens at 3.22 m | config/hardware.yaml; calibrated coverage and rectangular safety checks |
| Printable marker PDF | docs/markers/drone_markers_100mm.pdf ( drones ), docs/markers/markers.pdf ( floor tags ); scripts/make_markers.py |
| Repository access for the organizers | GitHub repository settings ( collaborators or visibility ) |
| Team swarm algorithm and control | core.py, controller.py, mission.py, safety_math.py |
| Upgraded ArUco implementation | positioning_adapter.py: edge refinement, gamma correction, resolution and coverage checks |
| Hardware adaptation | pluto_bridge.py, airlink_core.py, pluto_transport.py; configured firmware profile |
| Physical and simulation testing results | flight_logger.py, scripts/flight_report.py, scripts/plot_run.py, scripts/analyze_results.py; physical runs in evidence/; simulation in ../simulation |
| Formation error and positional error | Per-drone reference/estimate errors and pair-distance formation error |
| Synchronization and trajectory | Shared mission timeline; projected timing spread and trajectory plots |
| Inter-drone separation | Pairwise measured/predicted separation and collision monitor |
| Localization and drift correction | Independent-reference CSV and documented disturbance events; missing evidence labelled unmeasured |
| Limitations | Run observations and report limitation pages |

The hardware transport ( pluto_transport.py ) keeps the MSP v1 framing and packet layout of Drona's Pluto ROS 2 package / PlutoControl ( Protocol.py ) but is not that package: it drives all drones from one process with one socket per IP, lets commands expire instead of resending the last sticks, and reads the MagisV2 3.9.1 battery, version and command layouts. The reasons are in README.md ( "Drone link" ); Drona's package is used unmodified in the simulation workspace's earlier hardware path. The newer legacy climb-rate modulator is applied only to the explicit legacy firmware profile.

The static formation equations and outer PD controller are retained. The latest team code allows a configured 0.35 m minimum centre-to-centre separation, and the hardware configuration retains that setting. Direct circle entry therefore uses the team's existing transition; combined line-to-circle retains its vertical stagger. The original logger attachment is not substituted for the extended Airlink logger.

SOURCE_MANIFEST.json records hashes without linking to the identifying team repository. Local comparison backups are outside the submission folder.
