# Swarm Onboard Position Loop - Scout brief

[README](README.md) · [TASKS](TASKS.md) · [SCOUT](SCOUT.md) · [DESIGN](DESIGN.md)

Reconnaissance done in the planning session on 15 Nov 2026, from the local source ( FW v3.9.1 project, `PRIMUS_V5` ),
the official resource repo `DronaAviation/InterIIT-TechMeet-15.0`, the PS PDF and the MoM. The `pluto-scout` agent
was not available in that session, so the planner wrote this brief directly. Line numbers are from that snapshot.

## Existing pieces this feature can reuse

| Piece | Where | State |
|---|---|---|
| External-position complementary filter ( 3rd order, k1/k2/k3 from `time_constant_xy` = 1.5 s, delayed-base history buffer 6 × 100 ms ) | `flight/posEstimate.cpp` `PosXYEstimate ( )`, `checkPosition ( )`, `setPos ( )` | Works on `posX/posY/posZ` + `new_position`. Runs only when `localisationType == UWB` ( `mw.cpp:821` ). WHYCON branch swaps axes ( `inputX = -posY`, `inputY = -posX` ). Output `PositionX/Y` ( cm ), `VelocityX/Y` ( cm/s, int16 ). |
| Position → velocity → tilt PID | `flight/posControl.cpp` `PositionController`, `PosVelController`, `VelocityController`, `SimpleController` | Integer maths; gains taken from PID-profile slots `PIDPOS`, `PIDUSER`, `PIDPOSR`; output `PID_x / PID_y` clipped ±100 ( `CONTROL_ENDPOINT` ). No body-frame rotation. VICON branch empty. |
| Roll/pitch injection | `mw.cpp:413` in `annexCode ( )` | `if ( isLocalisationOn && ARMING_FLAG ( ARMED ) )` → `rcCommand [ ROLL/PITCH ] = getrcDataRoll/Pitch ( )`, else `resetPosIntegral ( )`. Applied before the HEADFREE rotation. |
| `isLocalisationOn` | `mw.cpp:1536-1540` | Set only under `#ifdef OPTIC_FLOW` ( off on `PRIMUS_V5`, `target.h:180` ) and by `Localisation_P::startLocalisation ( )`. |
| Position input | `mw.cpp:225-245` | UWB packet parser on UART2 only. No MSP handler for positions; MSP ID 216 is unused ( ROS has a legacy sender for it ). |
| Landing request pattern | `mw.cpp` `batteryCriticalAutoLand ( )` | `current_command = LAND; command_status = RUNNING;` with flip guard and "already landing" check. `MSP_SET_COMMAND` is ignored while `isLanding`. |
| Altitude setpoint | `API-Src/FC-Config-Setpoints.cpp:183` `setDesiredPosition ( Z, cm )` → `setAltitude ( )` | Z only. |
| Heading hold | `mw.cpp` `updateMagHold ( )`, MAG forced while a user yaw target is held | `PRIMUS_V5` has `MAG` ( AK09916 ) and `MAG_ENFORCE`. |

## Defects found on the path

1. `MSP_SET_COMMAND` ( 217, `serial_msp.cpp` ~1568 ) reads `read16 ( )`, but PlutoControl and the ROS driver send a
   **1-byte** payload, so it reads past the payload. There is no length check.
2. `setUserLoopFrequency ( f )` ( `API-Src/FC-Config-PID.cpp:83` ) stores `f * 1000`, and `mw.cpp` uses it as a µs
   interval, so 50 Hz runs at 20 Hz.
3. `setDesiredAngle ( AG_ROLL/PITCH )` writes the measured `inclination`, which the IMU overwrites. It is not a
   setpoint API.

## Protocol / transport facts

- MSP input buffer `INBUF_SIZE` = 64 bytes ( `serial_msp.cpp:355` ). A new packet must fit, header included.
- Used IDs: 200-215, 217, 218, 221, 222, 250, 253-255. 216 is legacy `MSP_SET_POS`. 230-232 are free in this firmware;
  confirm that the ESP passes them through.
- `MSP_SET_RAW_RC` 200: 8 channels, roll / pitch / throttle / yaw / AUX1-4.
- `Rx_ESP` mapping ( `RxConfig.cpp` ): AUX4 ARM, AUX3 BARO ( alt hold ), AUX2 Dev Mode, AUX1 MAG / HEADFREE ranges.
- The RC-loss failsafe lands ~2.5 s after the last RC frame. It cannot see a PC that keeps resending an old frame, or
  a camera that stopped.

## Budget

Unchanged `PRIMUS_V5` build ( porting guide ): flash 121.2 / 256 KB, static RAM 20.5 / 40 KB. Plenty of headroom for
a float estimator + controller ( estimate +4-8 KB flash, < 1 KB RAM ).

## Requirements that bind the firmware ( PS + MoM )

- ±10 cm max position error, ≥ 15 cm separation, 3 × 3 m arena, max height 10 ft, 2 attempts, 5 min setup.
- Detect and alert when tracking stops; autonomous flight must not continue without reliable position; land safely
  via supported interfaces.
- Telemetry available today: battery, Wi-Fi RSSI, attitude, baro altitude.
