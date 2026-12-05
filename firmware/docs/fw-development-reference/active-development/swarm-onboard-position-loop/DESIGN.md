# Swarm Onboard Position Loop - Design

[README](README.md) · [TASKS](TASKS.md) · [SCOUT](SCOUT.md) · [DESIGN](DESIGN.md)

## Options considered

| | A. PC controller, RC out | **B. Hybrid onboard loop ( chosen )** | C. Fully onboard swarm |
|---|---|---|---|
| How | Simulation controller on the PC turns desired velocity into roll / pitch / throttle RC values over MSP 200 | PC sends camera fix + setpoint + feed-forward per drone; firmware fuses and runs pos → vel → tilt | Trajectory and wave timing also in firmware, synced by a start / clock packet |
| Firmware change | Small: 217 fix, watchdog | Medium: new packet, estimator, controller, watchdog, gains | Large: B + trajectory generator + clock sync |
| Loop rate / latency | ~45 Hz minus Wi-Fi jitter, open loop between frames | Flight-loop rate on IMU, camera at ~30 Hz with age compensation | Same as B |
| Safety if PC stalls | Only the 2.5 s RC failsafe | Watchdog hovers then lands | Watchdog; also keeps flying the plan without fresh fixes ( bad ) |
| Sync of the 4 drones | PC clock | PC clock ( setpoints ) | Clock sync over Wi-Fi: hard |
| Risk | Gains depend on Wi-Fi timing | New flight code to validate | Highest |

Chosen **B** ( user, 15 Nov 2026 ). Option A remains the fallback: the stock RC path is untouched, so the PC can still
fly a drone without the new packet.

## Data flow

```text
Camera → PC: detection, marker ID, Kalman, mission clock, trajectories, separation check
          │  per drone, ~30 Hz, TCP to its own IP
          ├─ MSP_SET_RAW_RC ( 200 )   AUX: ARM, ANGLE, ALT_HOLD, MAG ( not HEADFREE ); sticks centred, throttle 1500
          └─ MSP_SWARM_SET  ( new )   camera x,y,z · setpoint x,y,z · feed-forward vx,vy,vz · seqs · age · flags
                         ▼
MagisV2 ( every loop, independent of Dev Mode / plutoLoop )
  swarm packet store ─► watchdog state machine ─► LAND request ( batteryCriticalAutoLand pattern )
         │                       │ ACTIVE
         ▼                       ▼
  estimator ( posEstimate, camera input, age compensation ) ─► pos → vel → tilt controller
                                                                │ arena → body via heading
                                                                ▼
                                       rcCommand [ ROLL / PITCH ] ( annexCode, mw.cpp:413 )
  camera Z − baro Z ( slow ) ─► altitude-hold setpoint offset ( setAltitude ), plus the Z-wave setpoint
                         ▼
  MSP_SWARM_STATUS ( new, polled ~10 Hz ) ─► PC dashboard / logs
```

## Packet ( draft, frozen in task 1 )

Little-endian, explicit serialisation ( never a C struct copy ). Lengths are checked exactly; a wrong length or
version is rejected without refreshing any timer.

`MSP_SWARM_SET` ( proposed ID 230, 28 bytes ):

| Field | Type | Unit |
|---|---|---|
| version, droneId, session, flags | 4 × u8 | flags: b0 tracking valid, b1 ACTIVE request, b2 LAND request, b3 latch reset ( on the ground only ) |
| ctrlSeq, visionSeq | 2 × u16 | wrap-aware |
| visionAge | u16 | ms, camera exposure → send |
| meas x, y, z | 3 × i16 | mm, arena frame |
| setpoint x, y, z | 3 × i16 | mm, arena frame |
| feed-forward vx, vy, vz | 3 × i16 | mm/s |

`MSP_SWARM_STATUS` ( proposed ID 231, out, ≤ 40 bytes ): version, droneId, state, fault bits, last ctrlSeq / visionSeq,
age at the FC, estimated x / y ( mm ), vx / vy ( mm/s ), tilt command roll / pitch ( decideg ), altitude setpoint and
baro estimate ( cm ), heading, vbat.

`MSP_SWARM_GAINS` ( proposed ID 232, in / out ): Kp_pos, Kp_vel, Ki_vel, Kd_vel, tilt limit, tilt slew, Z-correction
gain and limit, timeouts, geofence. Held in RAM; optionally saved to EEPROM.

## Frames and heading

Decision: **fixed heading hold**. All drones hold one mag heading. At takeoff the PC sends the arena x-axis bearing
relative to magnetic north once ( part of the gains / config message ). The firmware rotates arena-frame errors through
`( heading − arenaBearing )` into body roll / pitch. The IMU's earth-frame accel ( `accSum` ) is rotated by the same
offset before fusion. Positive axes and signs are checked one axis at a time on the bench ( task 6 ).

## Watchdog states

```text
DISABLED ──packet valid──► READY ──ACTIVE flag + armed + ANGLE + ALT_HOLD + fresh fix──► ACTIVE
ACTIVE ──fix stale > T_hover ( 250 ms )──► HOVER_HOLD ( zero tilt, alt hold ) ──fresh again──► ACTIVE
HOVER_HOLD ──stale > T_land ( 1 s )──► LANDING
ACTIVE / HOVER_HOLD ──ctrlSeq stalled > T_ctrl, LAND flag, geofence breach, invalid / wrong session──► LANDING
LANDING ──disarm──► LATCHED ──latch-reset flag on the ground──► DISABLED
```

Freshness is refreshed only by an accepted packet that **advances** its sequence. A repeated `visionSeq` ages out by
the FC's own receive timer plus the declared `visionAge`. The PC and FC clocks are never subtracted. The timeouts are
starting guesses until latency is measured on Airlink ( task 1 ).

## Out of scope

Formation planning, trajectory generation, inter-drone separation ( it needs all four positions: PC ), camera
calibration, the PC-side ROS / PlutoControl changes ( listed in task 1 so the interface is shared ).
