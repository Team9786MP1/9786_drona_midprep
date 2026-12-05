# Physical test evidence

Run folders from real flights with this stack, written by the container ( `flight_logger.py` ). The
raw ROS message dump `topics.jsonl` ( 20-140 MB per run ) and `post_flight.log` are left out.
Each run folder holds:

| File | Content |
|---|---|
| `video.mp4`, `video_stills.jpg` | Video of the flight and six frames from it |
| `samples.csv` | 20 Hz per drone: reference, estimate, error, requested and sent command, tag validity, telemetry, separation |
| `events.csv` | Mission phases, safety modes, landing reasons, link events |
| `hardware.yaml` | The exact configuration flown ( readiness flags `true` ) |
| `report.txt` | Timeline, landing reason, per-drone drift, tag detection, battery, closest pair ( `scripts/flight_report.py` ) |
| `plots/` | Position, velocity, error, acceleration, separation, top view, `summary.csv` ( `scripts/plot_run.py` ) |
| `camera_frames.csv`, `summary.json`, `source_manifest.json`, `build_dependencies.txt` | Frame timing, run summary, software provenance |

## Runs

| Folder | Drones | Mission | Result |
|---|---|---|---|
| [`2_drone_circle`](2_drone_circle/) | 2 ( tags 0, 1 ) | **Circle**, radius 0.43 m, 0.80 m, `circle_omega` 0.30 rad/s, wave_amplitude 0.1m | Take-off, stabilize, formation, then **25.7 s of the circle: the reference turned 408 deg and the drones one full turn** ( measured 359 deg for d1, 387 deg for d2 ), on opposite sides of the ring ( 166 deg apart on average, target 180 ). RMS horizontal error 0.15 / 0.17 m on the circle, 0.08 / 0.12 m in formation; closest pair 0.51 m. Landed when d1's tag was missed for longer than the 1.0 s vision grace |
| [`2_drone_line`](2_drone_line/) | 2 ( tags 0, 1 ) | **Line**, 0.64 m spacing, 0.80 m wave_amplitude 0.1m| Take-off, stabilize, formation, then **27.3 s holding the line** with tags seen 100 % of the time. RMS horizontal error 0.13 / 0.12 m on the line, 0.11 / 0.08 m in formation. Landed by the separation rule: the pair came to 0.33 m |
| [`3_drone_line`](3_drone_line/) | 3 ( tags 0, 1, 6 ) | **Line**, 0.64 m spacing, 0.80 m wave_amplitude 0.1m| Take-off, stabilize and 4 s of formation. RMS horizontal error 0.11-0.17 m in formation. Landed by the separation rule: d2 and d3 came to 0.30 m. The video is a screen recording with the camera preview |



Every reported number can be recomputed from `samples.csv`:

```powershell
python scripts\flight_report.py evidence\2_drone_circle
python scripts\plot_run.py evidence\2_drone_circle
```
