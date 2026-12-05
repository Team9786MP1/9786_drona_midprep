# Swarm Onboard Position Loop

[README](README.md) · [TASKS](TASKS.md) · [SCOUT](SCOUT.md) · [DESIGN](DESIGN.md)

| | |
|---|---|
| **Status** | **Active** ( planned 15 Nov 2026 ) |
| **Mode** | `feature` |
| **Branch** | - ( no Git repository in this project folder yet: create one before task 2 ) |
| **Target** | `PRIMUS_V5` ( Pluto 1.2 ), receiver `Rx_ESP`, Wi-Fi STA mode |
| **Origin** | Inter IIT Tech Meet 15.0 swarm challenge: port the team's simulation ( `sksite05/InterIIT-15.0` ) to four physical Pluto drones on Drona's Airlink platform |

**Goal.** Fly the simulation's swarm tasks on real drones: Task 1, a line with a travelling Y-wave, and Task 2, a
circle with synchronised Z oscillation. Both must hold ±10 cm position error and ≥ 15 cm separation in a 3 × 3 m arena.
The ground-station PC keeps vision, identity tracking, the Kalman filter, the shared mission clock, trajectories and
inter-drone separation. Each drone closes its own position loop onboard. It receives camera position + setpoint +
feed-forward velocity over a new MSP packet and runs estimator → position → velocity → tilt at loop rate. Z is the
barometer altitude hold, with a slow camera-height correction on its setpoint. An always-running watchdog lands the
drone when tracking, the controller or the link goes bad. The choice and its alternatives: [DESIGN.md](DESIGN.md).

**Why onboard.** A PC-side controller would send RC over Wi-Fi at about 45 Hz with tens of ms of jitter. The
onboard loop runs at the flight-loop rate on fused IMU + camera data, and keeps a safe state if the PC stalls.

**Gotchas.**

- Drona confirmed custom HEX can be flashed on Airlink drones. Every Airlink slot is 1 hour, so gains and limits must
  be tunable over MSP without a reflash ( task 10 ).
- The simulation repo is private and was not readable when this was planned. The plan uses the `devo`-branch summary
  in [`docs/INTERIIT_HARDWARE_PORTING_GUIDE.md`](../../../INTERIIT_HARDWARE_PORTING_GUIDE.md). Task 1 reconciles it
  with the current code.
- The baro ground reference must never be re-zeroed in flight ( `FLIGHT_INVARIANTS.md` ). The camera Z correction
  moves the altitude **setpoint** only.
- `plutoLoop ( )` stops on Dev Mode or RC loss ( `mw.cpp:1156` ), so the controller and watchdog must not live in
  `PlutoPilot.cpp`.
- PlutoControl's default AUX1 = 1500 selects HEADFREE on `Rx_ESP`. The PC must send the MAG range, not HEADFREE.

**Open items.** See the Resume block in [TASKS.md](TASKS.md).
