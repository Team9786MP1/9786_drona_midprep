# Swarm Onboard Position Loop - Tasks

[README](README.md) · [TASKS](TASKS.md) · [SCOUT](SCOUT.md) · [DESIGN](DESIGN.md)

## Resume

| | |
|---|---|
| **Current task** | none: run /pluto-task next ( task 1 ) |
| **Next step** | Get read access to `sksite05/InterIIT-15.0` and check the `devo` summary against the current simulation code |
| **Open questions** | Does the Drona ESP pass MSP IDs 230-232 through? Measured Wi-Fi RTT / jitter in STA mode with 4 drones? |
| **Blocked on** | Simulation repo access ( task 1 ); Airlink slot from 16 Nov for latency and flights |
| **Last updated** | 2026-11-15 |

## Summary

| | |
|---|---|
| **Mode** | feature |
| **Goal** | Each Pluto closes its own position loop on camera fixes sent from the ground station, so four drones fly Task 1 ( line + Y-wave ) and Task 2 ( circle + Z oscillation ) within ±10 cm, and land safely when tracking is lost |
| **Done when** | One drone tracks a 30 cm sinusoid within ±10 cm ( RMS and max in the log ); four drones fly both tasks with ≥ 15 cm separation; cutting the camera feed puts the drone in HOVER_HOLD then LANDING with no resume |
| **Target** | PRIMUS_V5 |
| **Analysis** | Option B, hybrid onboard loop ( [DESIGN.md](DESIGN.md) ) |
| **Pipeline docs affected** | subsystems/MSP_Communications_Pipeline.md, subsystems/Optic_Flow_Position_Control.md ( becomes external-position control ), subsystems/Failsafe_Subsystem.md, subsystems/User_Space_API.md ( setUserLoopFrequency ), dev-guide/FLIGHT_INVARIANTS.md |
| **Order** | 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8 → 9 → 10 → 11 → 12 → 13 → 14 → 15 → 16 |

## Index

| # | Title | Status | Depends on | Skills / agent |
|---|---|---|---|---|
| 1 | Interface spec: reconcile with the simulation, freeze packet, measure latency | todo | - | pluto-flighttest |
| 2 | Fix `MSP_SET_COMMAND` payload width | todo | 1 | pluto-rules |
| 3 | Fix `setUserLoopFrequency` Hz → µs | todo | - | pluto-rules |
| 4 | Swarm MSP packets: receive, validate, report ( no flight authority ) | todo | 1 | pluto-rules, cpp-pro |
| 5 | Always-running autonomy watchdog and LAND arbitration | todo | 4 | pluto-rules |
| 6 | Bench test: protocol, watchdog, axis signs ( props off ) | todo | 2, 4, 5 | pluto-flighttest |
| 7 | Camera-input position estimator | todo | 4 | pluto-rules |
| 8 | Position → velocity → tilt controller with arena → body rotation | todo | 5, 7 | pluto-rules |
| 9 | Z: camera correction of the altitude-hold setpoint and the Z-wave | todo | 5, 7 | pluto-rules |
| 10 | Runtime gains and limits over MSP | todo | 8, 9 | pluto-rules |
| 11 | Flight-log fields for tuning | todo | 8, 9 | pluto-flighttest |
| 12 | Build gate | todo | 2-5, 7-11 | pluto-build |
| 13 | Hardware validation: one drone, then two, then four | todo | 12 | pluto-flighttest, pluto-log-analyst |
| 14 | Architecture & pipeline docs ( PIPELINE_UPDATE.md ) | todo | 13 | graphify, spec-to-code-compliance |
| 15 | Topic review | todo | 14 | pluto-reviewer agent |
| 16 | Graph refresh & commit | todo | 15 | graphify, pluto-commit |

Status values: `todo`, `in-progress`, `done YYYY-MM-DD`, `blocked (<why>)`, `dropped (<why>)`.

## Tasks

### 1. Interface spec: reconcile with the simulation, freeze packet, measure latency

**Description.** Read the current simulation ( `sksite05/InterIIT-15.0` ) and confirm or correct the `devo` summary.
Check: controller structure and gains, desired-velocity output, mission-clock rate, trajectory parameters ( line
spacing, wave amplitude and period, circle radius, Z amplitude ), timeouts and safety limits. Write `INTERFACE.md` in
this folder: arena axes, origin, units ( mm, mm/s, decideg ), heading convention and arena bearing, packet layouts from
DESIGN.md ( frozen with final IDs ), send rates, and the AUX values the PC must send on `Rx_ESP`: ARM, ANGLE, ALT_HOLD,
MAG ( not HEADFREE ), throttle 1500. In the first Airlink slot, measure MSP round-trip time and jitter per drone with
four drones on the router, and camera-to-send latency. Set T_hover, T_land and T_ctrl from those numbers. List the
PC-side changes the interface needs: one socket per drone IP, the packet encoder, the status decoder, and a RC
heartbeat that never auto-centres AUX.

- **Depends on:** -
- **Skills / agent:** pluto-flighttest ( latency measurement plan )
- **Files:** `INTERFACE.md` ( new, this folder )
- **Safety impact:** none ( spec only ); timeouts chosen here bound every later safety decision
- **Done when:** INTERFACE.md agreed by the user; RTT p50 / p99 and camera latency recorded; the three timeouts have a number and a reason
- **Rollback:** -
- **Status:** todo
- **Result:**

### 2. Fix `MSP_SET_COMMAND` payload width

**Description.** `serial_msp.cpp` ~1568 decodes command 217 with `read16 ( )`, but PlutoControl and the ROS driver send
one byte. Check `currentPort->dataSize`: accept 1 byte ( `read8` ) and a 2-byte legacy form if the Pluto app needs it
( check the app ), and reject anything else with `headSerialError`. Validate the command value against the known
enum before it touches `current_command`. Keep the `! isLanding` guard and `takeOffFromUser = false`.

- **Depends on:** 1 ( confirms which clients and widths are in use )
- **Skills / agent:** pluto-rules
- **Files:** [serial_msp.cpp](../../../../src/main/io/serial_msp.cpp)
- **Safety impact:** take-off / land commands; a malformed packet must not start a take-off
- **Done when:** builds clean; bench: PlutoControl `take_off ( )` / `land ( )` work, and a truncated / oversize / unknown-value 217 changes nothing
- **Rollback:** revert the case block
- **Status:** todo
- **Result:**

### 3. Fix `setUserLoopFrequency` Hz → µs

**Description.** `FC-Config-PID.cpp:83` stores `frequency * 1000`, which `mw.cpp:1178` uses as a µs interval
( 50 Hz runs at 20 Hz ). Store `1000000 / frequency`, rounded, and keep the 3.5-2000 Hz clamp. Check every caller
( `grep setUserLoopFrequency` ) and the `docs/API/` wiki. The swarm code does not need it, but test code in
`PlutoPilot.cpp` that logs at a set rate does. Independent of the rest; can be done any time.

- **Depends on:** -
- **Skills / agent:** pluto-rules
- **Files:** [FC-Config-PID.cpp](../../../../src/main/API-Src/FC-Config-PID.cpp)
- **Safety impact:** user RC overrides expire at `max ( 250 ms, 2 × userLoopFrequency )`; at a faster loop the expiry gets shorter, so check that override users still re-assert in time
- **Done when:** builds clean; bench log shows 50 Hz `plutoLoop ( )` ticks at 20 ms ± 1 ms
- **Rollback:** revert the line; behaviour change, so bump the API version
- **Status:** todo
- **Result:**

### 4. Swarm MSP packets: receive, validate, report ( no flight authority )

**Description.** New module `src/main/flight/swarm.cpp / .h`, added to its Makefile group. Decode `MSP_SWARM_SET`
with an exact length and version check, explicit little-endian reads, range checks and wrap-aware sequence advance.
Store the fix, setpoint, feed-forward, flags, the FC receive time ( `micros ( )` ) and the declared age. Reject a
stale, repeated, wrong-session or wrong-ID packet without refreshing any timer. Add `MSP_SWARM_STATUS` ( out ) with
the fields in DESIGN.md. In this task the data only feeds the status reply: nothing writes `rcCommand`, the altitude
setpoint or the command state. Keep the reply small, because `uartWrite ( )` does not check the TX ring.

- **Depends on:** 1
- **Skills / agent:** pluto-rules; cpp-pro for the decoder
- **Files:** `src/main/flight/swarm.cpp` / `.h` ( new ), [serial_msp.cpp](../../../../src/main/io/serial_msp.cpp), [Makefile](../../../../Makefile)
- **Safety impact:** none by design ( report-only ); an MSP parser bug could corrupt other replies, so stay within `INBUF_SIZE` 64
- **Done when:** builds clean; bench: PC sends at 30 Hz, the status echoes the seqs and data; malformed / old / wrong-session packets show in a reject counter and do not refresh the age
- **Rollback:** remove the two `case` blocks; the module is then dead code
- **Status:** todo
- **Result:**

### 5. Always-running autonomy watchdog and LAND arbitration

**Description.** In `swarm.cpp`, the state machine from DESIGN.md ( DISABLED / READY / ACTIVE / HOVER_HOLD / LANDING /
LATCHED ), ticked from `loop ( )` every iteration next to `batteryCriticalAutoLand ( )`, not from `plutoLoop ( )`.
ACTIVE needs: armed, ANGLE, ALT_HOLD, heading hold available, a fresh fix, a fresh controller seq, inside the geofence,
and the ACTIVE flag. A landing uses the `batteryCriticalAutoLand` pattern ( `current_command = LAND`, flip guard,
"already landing" check ) and is re-asserted each loop until it disarms. LATCHED clears only on the ground, by the
latch-reset flag. Geofence: arena 3 × 3 m minus a margin, and a height ceiling, checked on the fused estimate. Show the
state on the RGB LED ( `RGB_SYSTEM` colours ) for the operator. Battery, crash and RC-loss failsafes keep their
precedence.

- **Depends on:** 4
- **Skills / agent:** pluto-rules
- **Files:** `src/main/flight/swarm.cpp`, [mw.cpp](../../../../src/main/mw.cpp)
- **Safety impact:** **high**: adds an automatic LAND source; must not land on a single late packet, must not cancel or be cancelled by another landing, must not resume after a latch
- **Done when:** builds clean; the bench cases in task 6 pass
- **Rollback:** compile the tick out ( one call in `loop ( )` )
- **Status:** todo
- **Result:**

### 6. Bench test: protocol, watchdog, axis signs ( props off )

**Description.** With the propellers removed, verify: AUX mapping and that HEADFREE stays off; 217 decoding; packet
rejects; each watchdog transition. Stop the camera, freeze the controller while the sender repeats the last packet,
send an old seq, pull Wi-Fi, reconnect: the right state each time and no automatic resume. Then move the drone by hand
along +X and +Y of the arena and rotate it in yaw. Check that the estimate and the ( logged, not yet applied ) tilt
command have the right signs at several headings.

- **Depends on:** 2, 4, 5
- **Skills / agent:** pluto-flighttest
- **Files:** `TESTING.md` ( new, this folder ), test `PlutoPilot.cpp` kept under `test/`
- **Safety impact:** props off throughout
- **Done when:** every case in TESTING.md passes, with a log
- **Rollback:** -
- **Status:** todo
- **Result:**

### 7. Camera-input position estimator

**Description.** Make `posEstimate.cpp` usable for the swarm source. Add a `LOC_CAMERA` input fed from the swarm store
( mm → cm, arena frame ). Rotate `accSum` from the mag frame into the arena frame using the arena bearing. Replace the
fixed 6 × 100 ms history delay with one that matches the measured `visionAge` + transport latency. Reject a jump larger
than a set limit, and re-seed with `setPos ( )` on entering ACTIVE. Run `PosXYEstimate ( )` for this source in
`CALCULATE_ALTITUDE_TASK` ( `mw.cpp:821` ). Keep the UWB path byte-for-byte unchanged. Float maths with `f` helpers
only.

- **Depends on:** 4
- **Skills / agent:** pluto-rules
- **Files:** [posEstimate.cpp](../../../../src/main/flight/posEstimate.cpp), [posEstimate.h](../../../../src/main/flight/posEstimate.h), [mw.cpp](../../../../src/main/mw.cpp)
- **Safety impact:** estimate feeds the controller and the geofence; a wrong sign or frame drives the drone away
- **Done when:** builds clean; hand-carried log: estimate within 3 cm of camera at rest, velocity sign correct, lag ≤ one camera frame
- **Rollback:** source not selected → estimator idle
- **Status:** todo
- **Result:**

### 8. Position → velocity → tilt controller with arena → body rotation

**Description.** A new float controller in `swarm.cpp`; the legacy integer `posControl.cpp` stays as it is for UWB.
Setpoint extrapolated between packets with the feed-forward velocity, capped at T_hover. Position P → desired velocity
( + feed-forward, limited ) → velocity PI with accel-based D → arena-frame tilt. Rotated by `heading − arenaBearing`
into body roll / pitch, tilt-limited, slew-limited, anti-windup, integrator reset on engage. Output to `rcCommand` via
the `mw.cpp:413` path, with `isLocalisationOn` driven by the watchdog: true only in ACTIVE, zero tilt in HOVER_HOLD.
Hold one fixed heading through the existing user-heading path so MAG mode stays forced. The pilot's sticks must still
override: deflection beyond the deadband drops the drone to HOVER_HOLD. Start gains from the simulation, scaled for
the real plant.

- **Depends on:** 5, 7
- **Skills / agent:** pluto-rules
- **Files:** `src/main/flight/swarm.cpp`, [mw.cpp](../../../../src/main/mw.cpp)
- **Safety impact:** **high**: takes over roll / pitch in flight
- **Done when:** builds clean; flight ( task 13 ) single-axis steps and hover within ±10 cm
- **Rollback:** ACTIVE never entered ( PC does not set the flag ) → stock behaviour
- **Status:** todo
- **Result:**

### 9. Z: camera correction of the altitude-hold setpoint and the Z-wave

**Description.** On entering ACTIVE, store the offset between camera Z and baro altitude. The packet's setpoint Z
( which carries the Task-2 oscillation ) goes to the altitude-hold setpoint as `setpoint − offset`. A slow, rate- and
magnitude-limited integrator on ( camera Z − estimated Z ) trims the offset for baro drift. The baro ground reference
is never re-zeroed, and the throttle stick stays centred ( 1500 ) so it does not move the setpoint. Check that the
setpoint-shaping profile from `althold-setpoint-shaping` passes a 0.3-0.5 Hz oscillation without too much lag. If it
doesn't, add a feed-forward bypass for this source.

- **Depends on:** 5, 7
- **Skills / agent:** pluto-rules
- **Files:** `src/main/flight/swarm.cpp`, [altitudehold.cpp](../../../../src/main/flight/altitudehold.cpp)
- **Safety impact:** altitude hold and landing ( landing keeps its own descent; the correction is frozen in LANDING )
- **Done when:** builds clean; flight: hover height within ±5 cm of camera Z over 2 min; ±15 cm Z-wave tracked with ≤ 10 cm error
- **Rollback:** correction gain 0 ( task 10 ) → plain baro setpoint
- **Status:** todo
- **Result:**

### 10. Runtime gains and limits over MSP

**Description.** `MSP_SWARM_GAINS` set / get for every constant in tasks 5, 7, 8 and 9: gains, tilt and slew limits,
Z-correction gain and limit, timeouts, geofence, arena bearing. Each is range-checked; changes are accepted only while
disarmed or in READY. Optionally save to EEPROM ( check `EEPROM_CONF_VERSION` impact ). This is what makes a one-hour
Airlink slot usable without reflashing.

- **Depends on:** 8, 9
- **Skills / agent:** pluto-rules
- **Files:** `src/main/flight/swarm.cpp`, [serial_msp.cpp](../../../../src/main/io/serial_msp.cpp)
- **Safety impact:** out-of-range gains rejected; no change in flight
- **Done when:** builds clean; bench: set → get round-trip, rejects out-of-range and in-flight writes
- **Rollback:** defaults compiled in
- **Status:** todo
- **Result:**

### 11. Flight-log fields for tuning

**Description.** A `PlutoPilot.cpp` test build ( kept under `test/` ) that logs state, fix age, estimate,
setpoint, tilt command, alt setpoint and baro alt at a fixed rate, under 130 bytes per tick. The PC also logs the
status packet ( `MSP_SWARM_STATUS` ). Agree the field list with `pluto-flighttest` so `tools/flightlog.py` can parse it.

- **Depends on:** 8, 9
- **Skills / agent:** pluto-flighttest
- **Files:** `test/PlutoPilot_swarm_log.cpp.txt` ( new, this folder )
- **Safety impact:** `Monitor_Print` budget only
- **Done when:** a bench log parses with `tools/flightlog.py`
- **Rollback:** restore the template `PlutoPilot.cpp`
- **Status:** todo
- **Result:**

### 12. Build gate

**Description.** `bash .claude/skills/pluto-build/driver.sh --gate PRIMUS_V5`: no new warnings under `src/`, and flash
and RAM fit. Record flash / RAM against the 121.2 KB / 20.5 KB baseline.

- **Depends on:** 2-5, 7-11
- **Skills / agent:** pluto-build
- **Files:** -
- **Safety impact:** none
- **Done when:** gate exits 0; sizes recorded in CHANGES.md
- **Rollback:** -
- **Status:** todo
- **Result:**

### 13. Hardware validation: one drone, then two, then four

**Description.** Fly the stages, each with a log analysed before the next:
1. Hover in ACTIVE over a fixed point.
2. ±30 cm single-axis steps at three headings.
3. A 30 cm sinusoid on X, then Y.
4. Z-wave alone.
5. Camera cut in flight → HOVER_HOLD → LANDING.
6. Controller freeze → LANDING.
7. Two drones in a line at the planned spacing.
8. Four drones: Task 1, then Task 2.

Record the RMS and max position error, the minimum separation and the sync spread between drones.
Keep hardware results separate from simulation, as the report requires.

- **Depends on:** 12
- **Skills / agent:** pluto-flighttest; pluto-log-analyst for long logs
- **Files:** `TESTING.md`
- **Safety impact:** flights; netted arena, kill switch ( disarm ) ready
- **Done when:** the Summary "Done when" is met with logs
- **Rollback:** flash the baseline HEX ( `DEFAULT_PRIMUS_V5_3.9.1.hex` )
- **Status:** todo
- **Result:**

### 14. Architecture & pipeline docs ( PIPELINE_UPDATE.md )

**Description.** Stage new versions of the pipeline docs listed in the Summary in `PIPELINE_UPDATE.md`, with
flowcharts whose every edge is a real call path. Write a `docs/API/` wiki for the swarm MSP messages. Add
CLAUDE.md flight-invariant lines: the swarm watchdog's LAND authority, the camera Z setpoint offset ( never a baro
re-zero ), and "no HEADFREE with the swarm source".

- **Depends on:** 13
- **Skills / agent:** graphify, spec-to-code-compliance
- **Files:** `PIPELINE_UPDATE.md`, `docs/API/SWARM_MSP_WIKI.md`
- **Safety impact:** none
- **Done when:** spec-to-code-compliance finds no drift
- **Rollback:** -
- **Status:** todo
- **Result:**

### 15. Topic review

**Description.** `pluto-reviewer` on the whole topic diff. Fix BLOCKING findings and re-run the gate.

- **Depends on:** 14
- **Skills / agent:** pluto-reviewer agent
- **Files:** -
- **Safety impact:** -
- **Done when:** no open BLOCKING findings
- **Rollback:** -
- **Status:** todo
- **Result:**

### 16. Graph refresh & commit

**Description.** `graphify update .`, `python tools/graph_labels.py`, then `/pluto-commit` ( all-target build,
version bump, docs promotion, staged commit message; the user commits ).

- **Depends on:** 15
- **Skills / agent:** graphify, pluto-commit
- **Files:** -
- **Safety impact:** -
- **Done when:** the user has committed
- **Rollback:** -
- **Status:** todo
- **Result:**

## Decisions log

- 2026-11-15 [decision] Option B, hybrid onboard loop: PC sends camera fix + setpoint + feed-forward; firmware runs estimator, position loop, watchdog.
- 2026-11-15 [decision] Z from baro altitude hold with a camera-height correction of the setpoint; no ToF sensor.
- 2026-11-15 [decision] Fixed mag heading hold for all drones; arena bearing sent once; no camera yaw in the packet.
- 2026-11-15 [decision] Engage by packet ACTIVE flag + armed + ANGLE + ALT_HOLD + fresh tracking; independent of Dev Mode.
- 2026-11-15 [decision] Drone identity from camera markers; firmware only echoes a configured ID.
- 2026-11-15 [decision] Output is this topic plan; implementation via /pluto-task.
- 2026-11-15 [assumption] Drona can flash custom HEX on Airlink drones ( user: confirmed ).
- 2026-11-15 [assumption] Simulation as described by the `devo`-branch summary ( desired-velocity output, PC Kalman, shared mission clock ); repo unreadable at planning time, reconciled in task 1.
- 2026-11-15 [assumption] T_hover 250 ms, T_land 1 s, packet rate ~30 Hz: starting values, set from measurements in task 1.
- 2026-11-15 [risk] The Drona ESP bridge may filter unknown MSP IDs; checked in task 4 / 6.
- 2026-11-15 [risk] Altitude-hold setpoint shaping may lag the Z oscillation ( task 9 ).
- 2026-11-15 [out-of-scope] Formation planning, trajectories and inter-drone separation onboard; camera and vision work; PC-side code ( interface listed in task 1 ).
