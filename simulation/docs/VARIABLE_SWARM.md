# Flying 2 to 10 drones and tuning the formation

## Choose the number of drones

### From the dashboard (one click)

```bash
cd ~/plutox_ws
bash scripts/swarm_dashboard.sh
```

Open http://localhost:8080, pick 2 to 10 under **Swarm size**, then press **Launch**.
Press **Relaunch with N drones** to switch sizes; the page stops Gazebo cleanly and
starts it again. Ctrl+C in that terminal also stops any simulation it launched.

### From a terminal

```bash
ros2 launch drona_swarm indoor_rgbd.launch.py num_drones:=10 vision_mode:=truth \
    performance_mode:=cpu opencv_window:=false spacing_scale:=1.0
```

`num_drones:=4` (the default) keeps your original world untouched. Any other number
needs `vision_mode:=truth`, because the camera marker tracker only knows the four
marked drones. Flight then uses Gazebo truth for localization; collision prediction,
the safety supervisor and onboard landing all run for every drone.

## How the extra drones are made

At launch, `drona_swarm.world_builder` copies the installed indoor world into
`~/.ros/drona_generated/` and:

* clones the last drone model to `drone_5 … drone_N` (same PlutoX model, mass and
  controller; every topic, namespace and plugin renamed), or removes drones above N;
* places all N drones on the floor in a ring, in the same angular order as the
  flight ring, so the formation transition never crosses paths;
* gives each extra drone its own coloured disc instead of a copy of drone 4's marker;
* adds a perspective camera (`/arena/perspective/image`) for the dashboard's 3D view.
  Turn it off with `perspective_camera:=false` to save CPU.

The bridge config is rebuilt the same way. Your installed world and YAML files are
never modified.

## Line wave, then circle (recommended mission)

Dashboard button **Line wave, then circle**, or:

```bash
ros2 service call /mission/select_line_circle_wave std_srvs/srv/Trigger '{}'
```

Every launch now places the drones on the floor in a line. The mission then runs:

| Phase | Default time | What happens |
|---|---|---|
| `takeoff` | 6 s | straight up to 1.1 m |
| `stabilize` | 3 s | hover |
| `line_formation` | 6 s | settle into exact line slots |
| `line_wave` | 20 s (slider, 6 to 120 s) | travelling wave along Y, faded in and out |
| `to_circle` | 8 s | move to the ring; neighbours pass above and below each other |
| `circle_wave` | until Hold or Land | ring rotates with a travelling Z wave |

Up to five drones fly one straight line. Six or more fly two parallel lines 0.90 m apart,
because one straight line of six or more with 0.56 m gaps does not fit the 3 m arena.
Ring slots are assigned with a minimum-total-distance plan (CAPT style) and a checkerboard
vertical stagger, which keeps every pair at least 0.59 m apart at the default settings for
2 to 10 drones. Preflight samples the whole flight and refuses a start with the reason if
any pair would come closer than 0.56 m or leave the arena.

## Formation limits

| Drones | Ring radius allowed | Default | Line + Y wave |
|---|---|---|---|
| 2 to 5 | 0.30 to 0.52 m minimum, up to 1.20 m | 0.95 m | one line |
| 6 | 0.61 to 1.20 m | 0.95 m | two rows |
| 8 | 0.79 to 1.20 m | 0.95 m | two rows |
| 10 | 0.98 to 1.20 m | 1.10 m | two rows |

The minimum keeps neighbouring drones at least 0.60 m apart (the warning distance is
0.56 m). The maximum keeps the ring inside the 1.26 m flight square. The very smallest
rings may be refused before takeoff from the line start; shrink the ring after it has formed.

Wave amplitude: 0 to 0.50 m. Wave period: 4 to 30 s.

## Changing radius and amplitude in flight

The sliders set ROS parameters on `/swarm_mission`. While flying, the reference moves
to a new radius at 0.08 m/s and a new amplitude at 0.05 m/s, so the drones never jump.
A radius chosen before the ring has formed is held and applied once the drones are on the ring.
A new wave period takes effect at the next start (changing it mid-wave would jump the
phase). The same works from a terminal:

```bash
ros2 param set /swarm_mission circle_radius 1.15
ros2 param set /swarm_mission wave_amplitude 0.25
```

Out-of-range values are refused with the reason, and nothing changes.

## Performance

Ten drones means 40 simulated rotors. On a laptop, use `performance_mode:=cpu`, and
tick **No Gazebo window** in the dashboard (or `headless:=true`) if the real-time
factor drops. Sim time drives every node, so a slower simulation is still correct,
just slower.

## Offline checks

```bash
python3 scripts/test_variable_swarm_offline.py
python3 scripts/test_dashboard_offline.py
```
