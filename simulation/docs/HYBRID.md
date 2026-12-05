# Hybrid architecture

`architecture:=hybrid` replaces the central controller, safety gate and bridge with
**one agent process per drone**. The agents share their state peer to peer and agree
on HOLD / LAND among themselves. The default stays `central`: nothing changes unless
you ask for `hybrid`.

```
Layer 1  Coordinator      mission node: sends a MissionPlan per command (start, stop, land)
                          plus a 5 Hz heartbeat. Not needed once the drones fly.
Layer 2  drone_agent x N  one process per drone. Each one computes its own slot of the
                          formation from the plan, flies its own drone, checks separation,
                          and shares a PeerState with every other agent (full mesh over ROS 2,
                          no master node).
Layer 3  Firmware         MagisV2 lands a drone whose link goes silent (and, optionally,
                          the AUX2 watchdog in firmware/PlutoPilot.cpp).
Shared input              positioning_adapter -> /swarm/estimated_state (the overhead camera)
```

Why an agent can fly without the coordinator: the formation reference is a pure function
of time and the start positions (`core.line_circle_reference`, `core.staged_reference`,
`core.land_reference`). Every agent that has the same plan computes exactly the same
reference (checked to 1e-12 m) and takes its own slot.

What it cannot do: a drone does not know its own X/Y. Position comes only from the
camera, so **if the camera is lost every agent lands**, as in central mode. There is no
drone-to-drone radio: stock Plutos only talk to the ground, so the peer-to-peer layer
runs on the ground computer(s).

## Running it

Simulation (the dashboard has the same choice under *Architecture*):
```bash
ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=truth num_drones:=4 architecture:=hybrid
ros2 service call /mission/select_line_circle_wave std_srvs/srv/Trigger '{}'
ros2 service call /mission/land std_srvs/srv/Trigger '{}'
```
Simulation only, to try the policies: `on_peer_loss:=hold`, `on_coordinator_loss:=land`,
`coordinator_grace:=10.0` on the same launch line (hardware reads them from `hardware.yaml`).

Hardware:
```bash
ros2 launch drona_swarm hardware.launch.py architecture:=hybrid ips:=<d1>,<d2>,<d3>,<d4> camera:=/dev/video0
```
or set `architecture: hybrid` at the top of `config/hardware.yaml`. Settings are in the
`agent:` section of that file.

Watch it:
```bash
ros2 topic echo /swarm/peer_state --qos-reliability best_effort
ros2 topic echo /drone_1/agent_report          # one agent's full state, lost peers, coordinator
```

## Showing that the agents talk to each other

```bash
ros2 run drona_swarm peer_links          # live table: who hears whom, ms since last message, messages/s
ros2 topic info -v /swarm/peer_state     # every drone_agent_dN is a publisher AND a subscriber
```
The dashboard's *Drone agents (hybrid)* card has the same table. A link turns `lost`
when an agent stops; the others' logs then show `peer dN lost` and the swarm decision,
without the coordinator being involved (stop `mission` first to prove it).

## Rules every agent follows

1. **Start handshake.** An agent takes off on a new FLY plan only when every other agent
   reports READY (camera position fresh, drone link alive, inside the arena).
2. **Agreement.** Each agent follows the strictest intent it hears from any live agent
   flying the same plan: **LAND > HOLD > NONE**. HOLD and LAND are latched. A coordinator
   HOLD or LAND plan clears a HOLD (never a LAND). A HOLD lasts at most `hold_timeout`.
3. **Own drone first.** Own camera position lost, own link dead or no lift-off: that
   agent lands its own drone (firmware LAND) and reports EMERGENCY. The others then
   follow `on_peer_loss`.
4. **Separation**, every control tick, against the other agents' shared positions and
   velocities:
   * each drone removes half of a pair's predicted closing speed (both drones act:
     reciprocal velocity obstacles);
   * a push-away term below 0.55 m, the repulsive part of the collision potential of
     Tolstaya et al. (CoRL 2019, eq. 9);
   * a lost drone is a vertical column from the floor up to its last height, so nobody
     hovers over a drone that is coming down;
   * actual distance under `collision.critical_distance` latches HOLD.
5. **Shared plan clock.** Every agent shares how far it lags behind its own reference
   and its plan time. All agents slow the plan clock by the same rule from the largest lag
   (full speed up to 10 cm, half speed from 30 cm), and pull their clock towards the
   others' average (distributed average consensus). A drone that cannot keep up slows
   the whole wave instead of breaking the formation.
6. **Geometry is fixed in flight.** Ring radius and wave amplitude are part of the plan,
   so they cannot be changed in the air in hybrid mode (they can on the ground).

## Settings (`agent:` in hardware.yaml)

| Setting | Default | Meaning |
|---|---|---|
| `on_peer_loss` | `land` | `land`: everyone lands in place. `hold`: the others hover, away from the lost drone, until `/mission/land` or `hold_timeout`. `continue`: the others keep flying (lost drone = obstacle column). |
| `on_coordinator_loss` | `continue` | `continue`: keep flying the plan for `coordinator_grace` s, then land together. `hold` / `land`: at once. |
| `peer_timeout` | 0.5 s | No PeerState for this long: that agent is lost (12 messages at 25 Hz). |
| `coordinator_timeout` | 1.0 s | No plan heartbeat for this long: coordinator lost. |
| `coordinator_grace` | 15 s | |
| `hold_timeout` | 20 s | |
| `clock_lag_ok`, `clock_lag_bad`, `clock_min_rate` | 0.10 m, 0.30 m, 0.5 | Shared plan clock. |
| `repulsion_gain`, `repulsion_range` | 0.05 m/s, 0.55 m | Push-away term. |

Simulation multiplies the timeouts by `timing_tolerance` (3.0), as for the central nodes;
hardware keeps them strict.
