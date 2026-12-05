# Result collection and interpretation

## Automatically recorded

- `samples.csv`: source, mission, attempt, phase, drone ID, target/measured XYZ and velocity, error, requested/safe velocity, RC values, link state and onboard telemetry.
- `events.csv`: mission, safety, tracking validity, collision and bridge-state changes.
- `topics.jsonl`: full reference/estimate/command/status messages plus receive times, camera ingress status and localization ages. This supports later timestamp alignment and audit beyond the sampled CSV.
- `summary.json`: running per-attempt/mission/phase/drone tracking statistics and formation/lag summaries.
- `camera_frames.csv`: the authoritative frame timestamps/sequence ( `video_index` is -1 without a video ). `camera.avi` is written only when the container is started with `-e AIRLINK_RECORD_VIDEO=1` ( off by default: it costs CPU, disk and frame latency ). The AVI nominal timebase is 20 fps and can differ from real capture rate. Do not measure latency from AVI playback speed.
- `hardware.yaml`, `source_manifest.json`, `build_dependencies.txt`: configuration and software provenance.
- `browser_camera.json`: requested and actual browser camera settings, with focus-control limitations reported by the browser.

The report script produces nine pages, `metrics.csv`, `evidence.json` and five PNG plots. It never marks the hardware test passed automatically.

## Mandatory report mapping

| PS 9.4 item | Measurement/output |
|---|---|
| Simulation and physical tests | Separate run directories and `source` fields; combined plots preserve run names. Included point-mass baseline is explicitly a simulation |
| Formation and position error | XYZ residuals, RMS, p95, maximum, coordinate-wise ±10 cm coverage; pair-distance shape error |
| Synchronization/trajectory | XY target/estimate paths; local projected time lag and all-four lag spread. Near-zero target speeds are excluded |
| Inter-drone separation | All-six-pair centre separation where all four are valid; minimum over those observed samples. Missing periods are not certified safe |
| Localization accuracy | Independent XYZ reference, synchronized to logged estimates; static/elevated calibration validation and bias |
| Drift correction | Documented disturbance time, affected drone, error recovery and 1 s sustained settling within 10 cm |
| Limitations/challenges | Completed `observations.json`, raw fault/status events and known measurement uncertainty |

## Independent localization measurement

Place `independent_reference.csv` in a run directory with:

```csv
time,drone_id,x,y,z
```

`time` is the same host epoch in seconds as `samples.csv`; XYZ is the **independently known body-origin position** in the same arena frame, in metres. For a static surveyed fixture, collect repeated known positions over the observation interval. For dynamic validation, use an independently calibrated measurement system and synchronize clocks. The analyzer matches within 50 ms and excludes unmatched points. Document reference uncertainty and marker/body offset in `observations.json`.

Do not fill this file with `/swarm/estimated_state`, desired reference positions or dashboard pseudo-odometry. That would falsely manufacture localization accuracy. Without independent evidence the report says **NOT MEASURED**.

## Drift and recovery

Place `disturbances.csv` in a run directory with:

```csv
time,drone_id,description
```

Record the real start of an approved disturbance while holding a stationary target, using the same epoch. The analyzer searches 20 s afterward for a continuous 1 s interval of valid tracking error ≤0.10 m; gaps >0.15 s interrupt the interval. A missing recovery is reported as not observed, not a zero settling time. This measures feedback tracking recovery, not absolute localization drift. For absolute drift, compare stationary estimates against the surveyed independent reference over time.

## Interpretation limits

Formation shape error can be small even if the whole swarm is translated. The position-error metrics capture that translation. The time-lag projection is a local approximation, not a full phase-estimation algorithm, especially around turning points. Pair separation is between defined body origins; separately establish any body/propeller-clearance interpretation with the organizer. The ±10 cm table checks each coordinate, while RMS/maximum 3D error use Euclidean distance.

CSV targets and estimates are sampled at the logger tick and can differ in source time. For precision timing claims, use recorded headers in `topics.jsonl`, align/interpolate the signals and quantify camera pipeline delay. The generated report is a first analysis and makes no stronger timing claim.
