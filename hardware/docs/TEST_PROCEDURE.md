# Session procedure and evidence

Do not treat a configuration flag as physical verification. Record who performed each check and retain logs/video.

| Stage | Action | Evidence/acceptance |
|---|---|---|
| Before slot | Book session; submit requirements sheet; transfer image; verify image ID | Organizer confirmation and image ID |
| Setup | Resolve real endpoints, board, firmware profile, AUX mapping and routing | Saved config; actual version/battery/attitude/status replies for each drone |
| Camera | Start browser capture on arena host, confirm ID-to-aircraft mapping, image size, scale, extrinsics | All four markers valid; measured latency/fps; held-out XYZ errors and uncertainty |
| Propeller-off | Verify RC signs/modes and telemetry freshness; command freeze, browser freeze, link loss, restart | Logs demonstrate no replay after deadline and no automatic rearm; onsite check of MCU failsafe |
| Individual aircraft | Use organizer's approved single-drone bench/flight procedure to identify throttle, tilt and yaw behavior | Actual response and limits; do not infer from Gazebo gains |
| Four-drone hover | Confirm fresh state, separation, ground placement, explicit mission authorization | Target/estimate, RC, battery, attitude, altitude; no unexpected saturation |
| Task 1 | Start line wave from a valid separated arrangement; observe several complete cycles | Phase-separated trajectory/formation/sync/separation graphs |
| Land/reset | Request hardware landing, wait for actual disarmed telemetry and onsite touchdown confirmation | Landing event, status and video; new container/run for next attempt |
| Task 2 | Start circle wave; several cycles with coordinated orbit/Z wave from team's mission | Same outputs with a distinct attempt/run ID |
| Feedback loss | Only in an onsite-approved controlled test, stop camera / stop controller, then observe landing | Invalid estimates, fault reason, no continuing RC stream, disarmed telemetry; no automatic resume |
| Drift | Approved small disturbance during a stationary target/hover test | `disturbances.csv`, recovery trajectory, settling time and saturation; no invented disturbance data |
| Finish | Land, confirm disarm, stop camera, then stop container | Retrieve complete `/data` directory; complete observations; generate report |

The supplied bridge uses the firmware's discrete takeoff and LAND commands. On normal flight a 20 ms host control loop produces bounded RC; each transport has a maximum 250 ms decision lifetime. During a landing transition it sends one neutral lateral frame, requests LAND, then stops refreshing RC/ARM; telemetry remains observed. A disconnected or completed-flight link never auto-reconnects into flight. Landing completion requires a recent disarmed status, not a fixed countdown.

If the whole process/container is killed, the Python guard cannot run. The MCU's verified RC-loss behavior is then authoritative (the inspected local firmware has a delay around 2.5 s). This is an explicit hardware validation item, not a claim of immediate host-independent landing.

The application currently requires four configured drones for its PS launch. One/two-drone characterization is a separate supervised activity using an approved tool/profile; the launch's count must not be changed casually while retaining four-drone trajectories.

The configured 90 s maximum flight requests landing. Initial controller limits are conservative starting values and still require measured plant tuning. Safety HOLD in the team supervisor becomes a latched onboard landing in this hardware bridge; this is deliberately documented behavior rather than indefinite zero-velocity replay.
