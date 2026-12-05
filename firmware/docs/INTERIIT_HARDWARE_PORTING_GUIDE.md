# Inter IIT: starting the MagisV2 hardware port

This is an implementation guide, not flight-ready firmware. No flight-control source was changed or flashed while preparing it. The user confirmed Pluto 1.2 with Primus V5, so the PlutoIDE target was changed to `PRIMUS_V5`. Findings below are from the local source and the linked Drona repositories. The simulation architecture is from the earlier review of the team's `devo` branch.

## 1. Recommended division of work

Keep camera detection, identity tracking, Kalman estimation, the shared mission clock, line/circle trajectories, formation safety and logging on the ground-station PC. Keep IMU processing, attitude/rate stabilization, motor mixing, barometer altitude control and final failsafe authority on MagisV2.

The simulation outputs a desired velocity. Physical Pluto interfaces principally accept RC channels and discrete flight commands. Add a hardware adapter between these layers:

```text
Camera -> position/velocity estimate -> existing swarm position controller
                                               |
                                        desired velocity
                                               |
                         NEW hardware velocity/actuation controller
                                               |
                             roll/pitch/yaw/throttle + flight actions
                                               |
                              MSP over TCP -> ESP -> MagisV2
                                               |
                                  attitude control -> motors
```

The new controller must use measured velocity to turn desired horizontal motion into bounded roll/pitch commands. It must account for yaw, coordinate frames, RC scaling, limits and slew rate. A velocity in m/s cannot be sent as an RC value. Do not assume Gazebo gains describe the physical plant.

For vertical control, choose one explicit arrangement. A practical first version uses the firmware's altitude-hold/climb response with an outer camera-height correction on the PC. Establish the camera/barometer height offset at takeoff and test the actual throttle-to-climb response. Do not run two independent altitude controllers that both directly own throttle. Preserve onboard landing authority.

The PS requires closed-loop hardware execution. The MoM permits firmware modification; it does not require moving the whole swarm algorithm onboard.

## 2. Confirmed transport and supplied software

- PlutoControl uses TCP sockets and MSP packets. Its supplied default is `192.168.4.1:23`; STA-mode addresses must come from the actual arena configuration.
- `MSP_SET_RAW_RC` is command 200. The normal eight-channel frame contains 16 payload bytes, in roll, pitch, throttle, yaw, AUX1, AUX2, AUX3, AUX4 order.
- `MSP_SET_COMMAND` is 217. The supplied clients use values 1 for takeoff and 2 for landing.
- The ROS driver subscribes to `/drone_command` and `/drone_ap_command`; its message contains RC values, not a Gazebo velocity `Twist`.
- The ROS driver has a global socket and a hard-coded default IP. Its `pluto_index` message field is not used to route commands in the inspected callback. Implement a distinct connection/state and namespace for each drone; four message IDs alone do not create four connections.
- The send loop sleeps 22 ms, approximately 45 Hz before overhead. Align the adapter's measured rate with the simulation controller; do not treat this as guaranteed real-time timing.
- The resources describe Foxy for the supplied ROS driver and Humble for the tutorial, while the reviewed simulation uses Jazzy. Verify the driver against your chosen ROS distribution; avoid replacing the whole simulation environment merely to run the sample.

Sources: [official resources](https://github.com/DronaAviation/InterIIT-TechMeet-15.0/blob/9ed59d748810a557b7955d61515765c7d5adbf6b/2-Software-Resources/README.md), [PlutoControl source](https://github.com/DronaAviation/plutocontrol/blob/a375ea3348b8a74fcae71e90ffb8e3397b5360f1/plutocontrol/Pluto.py), [ROS node](https://github.com/DronaAviation/pluto_ros2_package/blob/c38565bba0aeeb5a9f2741340b528cc3fda03940/pluto_ros2_package/plutodrone/plutodrone/PlutoNode.py), [ROS transport](https://github.com/DronaAviation/pluto_ros2_package/blob/c38565bba0aeeb5a9f2741340b528cc3fda03940/pluto_ros2_package/plutodrone/plutodrone/Common.py).

## 3. Your local starting point

- This directory is a PlutoIDE **SRC** project. The user confirmed **Pluto 1.2 / Primus V5**. `plutoide.ini` now selects `PRIMUS_V5`, replacing the initial `PRIMUS_X2_v1` selection.
- `PlutoPilot.cpp` has empty application hooks and already selects `Receiver_Mode(Rx_ESP)`.
- An ARM compiler is available on PATH. The unchanged flight-control source was built for `PRIMUS_V5`; results are recorded below.
- There is no Git repository in this directory or its parent chain. Preserve the original files and establish version control before making firmware changes. Record the actual firmware source revision as well as the binary version; a version label alone does not establish compatibility.

Build the unchanged flight-control source for the confirmed target through PlutoIDE. The equivalent terminal build is:

```bash
make TARGET=PRIMUS_V5
make TARGET=PRIMUS_V5 memory
```

The local build guide prescribes this warning gate for changes:

```bash
bash .claude/skills/pluto-build/driver.sh --gate PRIMUS_V5
```

The gate performs a clean build. Keep the existing warnings baseline; compare new warnings instead of regenerating it. The legacy `src/test` suite is documented as unmaintained, so use focused host-side tests for new packet/state-machine logic plus the firmware build.

Baseline verification completed with `bash .claude/skills/pluto-build/driver.sh --gate PRIMUS_V5`: exit 0, HEX generated, and no new warnings under `src/` relative to the supplied baseline. Flash usage is 121.2 KB / 256 KB; static RAM usage is 20.5 KB / 40 KB. The log is `Build/PRIMUS_V5/build.log` and the generated image is `Build/PRIMUS_V5/DEFAULT_PRIMUS_V5_3.9.1.hex`. These figures do not measure worst-case runtime stack use. Existing warnings remain; differences from the baseline can also reflect its different recorded compiler/target. No warning baseline was regenerated, no flight-control source was changed, and nothing was flashed. Build success does not resolve the protocol/control issues below or demonstrate flight readiness.

## 4. Compatibility issues to resolve before autonomous control

### Flight-command payload length

Both inspected clients encode command 217 with **one payload byte**. Local `src/main/io/serial_msp.cpp`, around line 1568, decodes it with `read16()`. It therefore reads beyond the supplied payload into the parser buffer. This is a source-level mismatch, not a hardware-tested failure report.

The first firmware patch should validate the payload length before reading, decode the agreed command width, validate the command value, and only then update command state. If preserving a verified legacy two-byte client is necessary, handle the one- and two-byte formats explicitly. Reject malformed lengths. Preserve landing ownership and arming checks. Add packet tests for both supported encodings and for truncated/invalid commands.

### External localization is not connected automatically

`src/main/API-Src/Localisation.cpp` only selects a localization type and returns `posX/posY/posZ`. The current Wi-Fi MSP parser has no `MSP_SET_POS` handler, although the ROS protocol contains a legacy sender for ID 216. The assignments found in the local flight source come from a UWB-specific path. Calling `Localisation.init(WHYCON)` does not establish the camera connection.

The existing localization controller also includes source-specific axis remapping; its VICON velocity-control branch is empty. Treat this as code to examine and validate, not a complete external-vision flight backend. For the recommended first port, the camera estimate remains on the PC; sending full positions into the MCU is optional.

### Loop timing and setpoint API semantics

`setUserLoopFrequency()` is documented in Hz but stores `frequency * 1000`; `mw.cpp` uses that result as a microsecond interval. Thus `setUserLoopFrequency(50)` currently schedules roughly 50 ms (20 Hz), not 50 Hz. If using this API, fix and test the Hz-to-period conversion (`1,000,000 / frequency`) and check existing callers.

The local `setDesiredAngle(AG_ROLL/AG_PITCH, ...)` writes the measured inclination variables, which the IMU also updates. Do not use it as a verified attitude-setpoint API. Use the actual RC command path for the first adapter, or implement a separate bounded attitude-setpoint path with correct arbitration. `setDesiredPosition()` currently handles Z only.

### Sample flight actions are not a landing state machine

The official keyboard sample calls `land()` and then immediately `disarm()`. The library's `land()` queues a command and does not wait for touchdown. A hardware adapter should request landing and wait for confirmed landing/disarm state or the firmware's landing completion. Also, the movement helpers set persistent RC values; they do not implement the automatic nudge timeout described in the sample's introductory comments.

## 5. Firmware modules and editing order

| Location | Work |
|---|---|
| `PlutoPilot.cpp` | Receiver/application setup and optional bounded diagnostics; no autonomous arm on boot. |
| `src/main/io/serial_msp.cpp` | Fix command-217 decoding; later decode a versioned autonomy-health/control message with strict length/range validation. |
| Proposed `src/main/command/autonomy_guard.h/.cpp` | Store validated command/vision freshness and implement the autonomy state machine. These files do not exist yet. |
| `src/main/mw.cpp` | Tick the autonomy guard in the always-running flight path and arbitrate its landing request with existing commands. |
| `src/main/command/command.cpp` and `src/main/API-Src/FC-Control-Command.cpp` | Reuse and verify landing behavior, including requests during takeoff and protection against subsequent commands cancelling a landing. |
| `src/main/API-Src/FC-Config-PID.cpp` | Correct user-loop period conversion if the autonomy implementation uses that API. |
| `Makefile` | Add each new compiled source to its explicit source group. |

Start the new autonomy message in **receive/validate/report-only mode**, with no flight-output authority. Keep existing RC, telemetry, battery, crash and link-loss behavior operational.

Choose the new message ID only after checking the actual firmware/client protocol and reserving it consistently. Suggested fields are protocol version, autonomy session, controller sequence, vision sequence, measurement age, tracking-valid flags, and any associated bounded command values. These are proposed fields, not an existing Drona packet format. Serialize fields explicitly with agreed units and byte order; do not transmit a native C++ struct layout.

## 6. The onboard watchdog is the essential firmware addition

Distinguish three failures:

1. Wi-Fi/TCP has stopped delivering data.
2. The controller has stopped updating, but a sender thread keeps retransmitting the previous RC command.
3. The camera has stopped updating, but the controller or transport remains alive.

An ordinary RC link-loss failsafe cannot detect the latter two by itself. Refresh controller freshness only on a new accepted controller sequence; track vision freshness separately. A repeated vision sequence may occur between normal camera frames, but it must age out if the camera stops. Reject malformed, out-of-order, expired and wrong-session data without renewing freshness.

Use a local monotonic receive timer, source sequence advancement and declared observation age. Bound transport latency separately; never subtract unsynchronized PC and MCU clocks as if they share an epoch. Bound outgoing queues so delayed TCP commands cannot accumulate indefinitely.

Proposed states:

```text
DISABLED -> READY -> ACTIVE -> LANDING -> DISARMED
                    |
                    +-- tracking/controller/link fault --> LANDING
```

Entering ACTIVE needs explicit operator authorization, fresh tracking and valid flight state. A latched landing must not resume a formation when packets return; require a deliberate reset after landing. Disarming in midair is not the normal tracking-loss response.

`plutoLoop()` stops when Developer Mode or receiver validity is lost (`mw.cpp:userCode`). Therefore the watchdog must not live only inside `plutoLoop()`. Run it independently in the flight loop. Also verify that the landing request is actually accepted: `Command_Land()` has state guards and cannot be assumed to preempt every active command on its first call.

Derive timeout values from measured camera/network latency and the allowed motion/separation budget. The simulation's timeout values are starting hypotheses, not flight-qualified settings.

## 7. Coordinate and mode checks

Document arena axes, body axes, positive yaw, radians/degrees, metres/centimetres and the altitude datum in one interface specification. Convert SI units once at the boundary. Test a positive command on each axis and repeat at several yaw headings.

For `Rx_ESP`, `src/main/API-Src/RxConfig.cpp` configures AUX4 for arm, AUX3 for barometer mode, AUX2 for Developer Mode, and AUX1 ranges for MAG/HEADFREE. The comment at the top of `PlutoPilot.cpp` describes ELRS; it is not the Wi-Fi mapping. In particular, PlutoControl's default AUX1 of 1500 selects HEADFREE under this mapping. Explicitly configure the mode so a ground-station yaw rotation is not applied a second time by HEADFREE behavior.

For loss of camera tracking, autonomous formation motion must end while onboard attitude/altitude sensing supports the landing. A new feature must preserve existing battery/crash/receiver fault handling.

## 8. Milestones and acceptance evidence

1. **Baseline:** correct board identified, unmodified build and flash/RAM figures recorded, recoverable original image retained.
2. **Protocol bench test, propellers removed:** telemetry, mode mapping and command decoding verified; malformed packets cannot arm or change commands. New autonomy packets only update diagnostic state.
3. **Watchdog bench test:** stop camera, stop controller while keeping the sender alive, repeat old packets, disconnect Wi-Fi and reconnect. Verify correct state transitions and no automatic rearm/resume.
4. **One-drone controlled flight:** validated takeoff/landing, hover, small single-axis motions, yaw/frame verification and altitude response. Identify the velocity-to-RC response before transferring simulation gains.
5. **Closed-loop tracking:** stationary target, straight segment, then a gentle sinusoid. Log reference/measured position and velocity, command age, camera age, RC output, attitude, altitude and fault state.
6. **Swarm:** two drones first, then four; retain the existing shared planner and safety checks. Demonstrate both formations and tracking-loss behavior. Keep hardware and simulation evidence distinct.

Your first firmware change should be the small command-decoding compatibility patch. Your first autonomy feature should be the receive-only freshness interface and always-running watchdog. Implement and validate the ground-station velocity-to-RC adapter alongside those changes.

## 9. Concrete change list mapped to the simulation

The remote branch heads were rechecked: `devo` remains `cfbb3c153157feb99f940f1dc7390c59355d8cc7`, `cv-dev` remains `862393363e8610cbc8012aa9c14c31525662720b`, and `main` remains `a68adf59efdec32acd0df2b7389356e16fca77ba`. The official resource hub remains `9ed59d748810a557b7955d61515765c7d5adbf6b`.

The recommended first Airlink implementation keeps the hardware velocity-to-RC controller on the PC. A native firmware velocity interface is a larger alternative described in section 10; it is not an additional requirement of the RC implementation. Both preserve the team's centralized, phase-synchronized formation methodology.

| Simulation component | Hardware work | Firmware scope |
|---|---|---|
| `mission.py` / `core.py`: line/circle waves and shared clock | Keep reference generation on the PC, using one host monotonic mission clock and measured update timing. | No onboard per-drone wave generators needed. |
| `rgbd_nodes.py` / external-vision pipeline | Replace simulated camera inputs with calibrated live image/depth and actual attitude telemetry. Remove ground-truth dependencies from flight inputs. | Receive freshness/validity for the minimum port; receive actual state too if using section 10. |
| `controller.py`: reference velocity plus PD correction | Preserve outer feedback and retune against measured hardware response. | No duplication of the same position controller onboard. |
| `gazebo_command.py`: desired velocity to Gazebo | Replace with an actual velocity-to-RC controller and per-drone MSP transport. | Accept/validate the RC stream and apply the autonomous-command ownership rules. |
| Simulation safety and `onboard_landing.py` | Keep global separation/boundary checks on the PC; implement the last-resort response on the physical MCU. | Independent watchdog, deterministic landing transition, neutralized stale lateral requests, preserved battery/crash/receiver behavior. |
| Dashboard and logs | Use actual accepted commands, measured state, battery, attitude and firmware fault reasons. | Add a bounded, versioned autonomy-status response. |

Implement the firmware changes as separate reviewable patches:

1. **Protocol compatibility:** fix and validate command 217's one-byte payload. Validate RC frame sizes/ranges for the selected eight-channel offboard path while preserving other documented clients. Malformed packets must not change arm, flight action or freshness state.
2. **Validated autonomy input:** add a small, versioned input module and parser. Track a session ID, controller sequence, observation sequence/age, validity, and command ownership. Bind freshness to the control decision it describes; an unrelated heartbeat must not authorize an old RC command. Specify how the two messages are paired, or carry bounded RC values and health together in one custom message. Do not allocate a custom MSP number without checking conflicts.
3. **Always-running watchdog:** tick it from `mw.cpp` regardless of Developer Mode. Detect transport silence, controller freeze and camera freeze independently. Source observation age and arrival timing need an explicit latency budget; arrivals alone do not establish fresh measurements.
4. **Landing arbitration:** integrate with `command.cpp` and the existing failsafe flow. Handle loss of vision during takeoff as well as formation flight. Cancel stale lateral/yaw requests while landing without overwriting its throttle profile. Preserve explicit operator disarm and existing battery/crash behavior. Clear autonomous authority and controller integrators on disarm, and require deliberate re-entry after faults.
5. **Offboard command bounds:** cap command magnitude, tilt-related requests, slew and altitude/climb requests at the ownership boundary. Use one documented frame and mode. Audit AUX mapping and HEADFREE; do not perform yaw compensation in two places. Initial limits need single-drone measurement, not a direct copy from simulation.
6. **Status telemetry:** return accepted session/sequence, armed/landing state, controller/vision age, active mode, rejection/failsafe reason and firmware/protocol version. Keep the existing attitude/altitude/battery telemetry. Budget serial bandwidth rather than printing verbose text in the control loop.
7. **Scheduling and build integration:** use a bounded periodic update with measured `dt`, no waits or blocking network work in the MCU loop, and correct wrap-safe monotonic timers. Fix `setUserLoopFrequency` if used. Add new `.cpp` files to the Makefile's explicit lists and build only `PRIMUS_V5` during this work.

Command 217 currently stores its `read16()` result in an eight-bit command variable. Consequently, the low command byte can still appear to work despite the payload over-read; this finding is a protocol/parser defect, not evidence that every takeoff/land request fails.

## 10. Alternative: preserve the velocity interface at the firmware boundary

Choose this route if the intended design specifically sends the simulation's `v_cmd` to MagisV2. It adds more firmware work than the recommended initial PC adapter, and requires measured camera velocity/state to reach the firmware. Do not implement both controllers simultaneously as competing owners.

Proposed modules such as `offboard_state`, `offboard_velocity` and `offboard_guard` are new code, not existing APIs. They would provide:

1. **External-state receiver:** decode drone/session identity, measurement sequence, explicit units/frame, XYZ position and velocity, observation age and health. Apply bounds and timestamp/sequence checks before updating one consistent state snapshot. The existing `Localisation.init()` / legacy message-216 sender does not supply this connection.
2. **Velocity setpoint receiver:** decode XYZ desired velocity plus a defined yaw target or yaw-rate mode, command sequence and lifetime. Decide whether the ground station or firmware owns the arena-to-body transform. Use finite/range checks and explicit signed serialization.
3. **Horizontal velocity controller:** close `v_cmd - v_measured`, with measured `dt`, output limiting and integral anti-windup if an integral term is used. Convert horizontal acceleration demands into roll/pitch setpoints according to the verified body-axis convention, then let the existing attitude/rate controller and mixer drive the motors. The legacy XY controller is incomplete for this use: its VICON branch does not produce outputs, and its existing scheduling is tied to other localization/optical-flow paths.
4. **A real attitude-setpoint injection path:** keep desired attitude separate from IMU-measured inclination. The current roll/pitch branches of `setDesiredAngle()` are not suitable for that interface. Resolve command ownership at a defined point before attitude/rate control, preserving manual and fault behavior.
5. **Vertical velocity/setpoint integration:** add an explicitly selected offboard input to the existing altitude cascade rather than writing the global `setVelocity` once; `applyMultirotorAltHold()` recalculates it from RC/landing/flip state. The onboard barometer/IMU must support landing without the camera. Align camera Z and the onboard altitude datum, then make transitions between normal flight and landing continuous. Current normal stick limits are 40 cm/s up and 30 cm/s down; revalidate the simulation's different limits against these.
6. **Freshness, arbitration and telemetry:** use the same always-running guard and fault handling in section 9. Report desired/estimated velocity, output saturation and mode in addition to acceptance status.

Keep line/circle planning, drone-to-drone phase assignment and global collision checking on the PC even with this native velocity interface. Each firmware instance controls one drone; it does not need all four drones' trajectories.

## 11. Airlink readiness and acceptance

There are two separate deliverables: a host application Docker image and, if using modified firmware, the matching `PRIMUS_V5` firmware image plus its protocol/configuration record. Docker does not automatically install the MCU firmware. The official resources permit firmware work but do not specify the remote flashing procedure, so coordinate the modified image and recovery method with Drona before the slot.

The host image must contain the live-camera configuration, calibration/marker-ID mapping, per-drone endpoints, controller gains/limits, launch entrypoint and logging. Correct the package-name/import inconsistencies found in the simulation review, and exercise the actual hardware launch path without Gazebo truth topics. Confirm camera type/depth availability with the allocated arena; the present RGB-D detector cannot silently substitute an uncalibrated RGB-only stream.

Keep the feedback loop on the Airlink host beside its hardware interfaces. Use the remote desktop/connection for operation and observation; do not place the flight-control loop across the user's WAN connection.

Before a four-drone demonstration, record evidence that:

- Valid commands reach the intended drone, and malformed/stale/replayed commands cannot renew autonomous authority.
- Camera freeze, controller freeze with an active sender, Wi-Fi loss, and loss during takeoff all produce the specified onboard response.
- Reconnection does not restart a trajectory or rearm automatically.
- One-drone tracking establishes axis signs, latency, altitude response, saturation behavior and hardware gains.
- Both swarm tasks use live state feedback and meet the MoM's position-error, arena, separation and synchronization requirements. Do not use the 15 cm minimum separation as the nominal planned spacing; include tracking and latency margins.
- Both firmware and host builds are identified, configurations are saved, and data/video logs can be collected.

Airlink sessions are listed as starting 16 November 2026. The official instructions require booking in advance and communicating camera/dependency/configuration requirements at least one working day before the session. No booking or communication to Drona was made while preparing this guide. [Official Airlink instructions](https://github.com/DronaAviation/InterIIT-TechMeet-15.0#remote-hardware-testing-airlink).

## References

- [Official PS](https://github.com/DronaAviation/InterIIT-TechMeet-15.0/blob/9ed59d748810a557b7955d61515765c7d5adbf6b/1-Documentation/problem-statement/Problem-Statement.md)
- [Official keyboard sample](https://github.com/DronaAviation/InterIIT-TechMeet-15.0/blob/9ed59d748810a557b7955d61515765c7d5adbf6b/3-Sample-Code/task1_builtin_wifi_control.py)
- [ROS packet encoder](https://github.com/DronaAviation/pluto_ros2_package/blob/c38565bba0aeeb5a9f2741340b528cc3fda03940/pluto_ros2_package/plutodrone/plutodrone/Protocol.py)
- [Localisation wiki](https://github.com/DronaAviation/MagisV2/wiki/Localisation)
- [RC interface wiki](https://github.com/DronaAviation/MagisV2/wiki/RC-Interface)
- Local `docs/fw-development-reference/dev-guide/BUILD_AND_VERIFY.md` and `FLIGHT_INVARIANTS.md`
- Supplied Minutes of Meeting: hardware/firmware flexibility, communication and tracking-loss requirements
