# Multi-Drone Vision Localization (`vision_localization`)

Pure-Python, zero-ROS 3D localization and state-estimation package engineered for the Pluto multi-drone swarm (4 physical drones, scalable to 10 in simulation).

This package sits between the overhead camera / detector feed (RGB WhyCon or RGB-D depth) and the ROS 2 swarm flight controller, transforming raw, unlabelled 3D detections into identity-locked, EKF-smoothed 3D Arena-Frame positions, velocities, and health states (`DroneState`) in `< 0.5 ms` per frame.

---

## Development Progress (`cv-dev` branch)

| Phase | Module | Status | Summary of Completed Capabilities |
| :--- | :--- | :--- | :--- |
| **Phase 1 & 2** | Workspace & Git Setup | Completed | Isolated `.venv` environment, pinned dependencies verified, `cv-dev` branch active |
| **Phase 3** | `config.yaml` & `config.py` | Completed | Validated YAML schema for `sim`/`hardware`, `3m x 3m x 3.05m` (10 ft) MoM arena bounds, $SO(3)$ camera pose, gating & EKF parameters |
| **Phase 4** | `calibration.py` | Completed | Lens undistortion, `P_arena = R @ P_cam + T` mapping, RGB-D `deproject_pixels_with_depth`, Kabsch SVD 4-corner floor calibration CLI |
| **Phase 5** | `detector.py` | Completed | `FrameDetections`, `Detector` ABC, `ArenaPointConverter`, `SimDetector` synthetic fault generator, `ExternalDetectorAdapter` |
| **Phase 6** | `gates.py` & `tracker.py` | Completed | 3-stage validation gates (`150 ms` staleness, 3D bounds, batched Mahalanobis $D^2$) + vectorized 6-DOF EKF & sticky watchdog |
| **Phase 7** | `association.py` & `pipeline.py` | Completed | Two-stage cascade Hungarian matcher + public `LocalizationPipeline` (`from_config`, `lock_ids`, `process_frame`, `reset`) |
| **Phase 8** | `run_offline.py` | Completed | Deterministic 10-drone Task 1 (Y-axis Line Wave) and Task 2 (Z-axis Circular Wave) synthetic benchmark (`0` ID swaps, `~1.1 cm` RMSE, `~0.33 ms` mean runtime) |
| **Phase 9** | `verify_and_plot.py` | **Completed** | Automated `pytest` & CLI verification suite (`10/10 PASS`) + 4-panel diagnostic dashboard (`output/verification_dashboard.png`) |
| **Phase 10** | `whycon.py`, `camera.py`, `run_live.py` | **Completed (synthetic tests only)** | WhyCon ring detector giving 3D positions from one RGB camera, USB webcam capture (MJPG, fixed focus, capture time stamps), live runner with launch-pad ID lock and marker-based extrinsic calibration, `test_whycon.py` (`7/7 PASS`). Not yet run on a real camera. |

---

## Completed Module Specifications (Phases 3–9)

### 1. Configuration & MoM Environment Alignment (`config.yaml` & `config.py`)
- **Arena Coordinate Frame**: Right-handed 3D frame in meters; origin `(0, 0, 0)` at reference floor corner, `+X`/`+Y` along `3.0 m × 3.0 m` floor walls, `+Z` vertically upward to `3.05 m` (`10 feet` MoM ceiling limit).
- **Pre-Takeoff Launch Pads (`start_positions`)**: Immutable `(N, 3)` floor coordinates used by `pipe.lock_ids()` to permanently bind `drone_id` (`0..N-1`) to physical drone Wi-Fi indices.
- **Validation**: Enforces $SO(3)$ rotation matrix constraints ($\det(R) = +1$, $R^\top R = I$), positive focal lengths, and strict timeout ordering.

### 2. Camera Calibration, 3D Mapping & RGB/RGB-D Support (`calibration.py`)
- **Rigid Transformation**: Vectorized camera-to-arena mapping $P_{\text{arena}} = (P_{\text{cam}} R^\top) + T$ (`CameraCalibrator.cam_to_arena`) and inverse `arena_to_cam`.
- **RGB-D Hardware Depth Deprojection**: `CameraCalibrator.deproject_pixels_with_depth(pixels_uv, depths_z)` converts 2D marker centers `(u, v)` and hardware depth `Z` into `(M, 3)` camera-frame 3D coordinates.
- **Fast 4-Corner Kabsch SVD Calibration (< 30 s setup)**:

    python -m vision_localization.calibration --verify-config

### 3. Detection & Adapter Layer (`detector.py`)
- **`ExternalDetectorAdapter` & `ArenaPointConverter`**: Live integration adapters converting raw `[x_cam, y_cam, z_cam]` camera-frame points (plus optional `drone_rpy_rad` tilt compensation) into `(M, 3)` Arena-Frame arrays.
- **`SimDetector`**: Offline synthetic fault generator injecting anisotropic 3D Gaussian noise, marker dropouts, false-positive clutter, wall reflections, latency, and anonymous row shuffling.

### 4. Three-Stage Pre-Association Validation Gates (`gates.py`)
1. **Timestamp Staleness Gate**: Rejects frames where `(now_ts - capture_ts) > 0.150 s`.
2. **3D Arena Bounds Gate**: Strips `NaN`/`Inf` rows and drops points outside `[0.0, 3.0] m` XY and `[-0.10, 3.05] m` Z.
3. **Vectorized Mahalanobis Gate**: Computes the `(N, M)` squared distance matrix $D^2(i,j) = (z_j - H \hat{x}_i)^\top S_i^{-1} (z_j - H \hat{x}_i)$ via batched `np.linalg.solve` against Stage 1 ($\chi^2_{3, \, 0.95} = 7.815$) and Stage 2 ($\chi^2_{3, \, 0.999} = 16.266$) thresholds.

### 5. Vectorized 6-DOF EKF Tracker & Sticky Watchdog (`tracker.py`)
- **Batched State & Covariance**: Stores all $N$ drones in contiguous arrays `X` `(N, 6)` (`[x, y, z, vx, vy, vz]`) and `P` `(N, 6, 6)`.
- **Joseph-Form Update**: Guarantees covariance symmetry and positive-definiteness on every measurement update.
- **Time-Based Watchdog**: `OK <= 0.10 s`, `DEGRADED <= 0.50 s`, sticky `LOST > 0.50 s` (behaving identically at 30 FPS and 60 FPS; cleared only via `pipe.reset()`).

### 6. Two-Stage Cascade Hungarian Association (`association.py`)
- **Stage 1**: Matches `OK` tracks against valid detections using the tight gate (`7.815`).
- **Stage 2**: Matches remaining `DEGRADED` tracks against remaining detections using the wide gate (`16.266`).
- **Proximity & Ambiguity Flagging**: Excludes sticky `LOST` tracks and flags `low_confidence = True` on close approaches (`<= 25 cm`, verified down to the MoM `15 cm` minimum separation limit with `0` ID swaps).

---

## Public API & ROS 2 / Controller Handover Contract (`pipeline.py`)

    from vision_localization.pipeline import LocalizationPipeline

    # 1. Initialize from config.yaml
    pipe = LocalizationPipeline.from_config("vision_localization/config.yaml")

    # 2. Pre-takeoff 1-to-1 Hungarian ID lock on floor launch pads
    pipe.lock_ids(first_frame_points_arena, capture_ts=0.0)

    # 3. Real-time per-frame update (30-60 Hz)
    swarm_states = pipe.process_frame(points_arena, capture_ts, now_ts)

    # 4. Reset single drone or full swarm between trials
    pipe.reset()

### Per-Frame Output Dictionary (`dict[int, DroneState]`)

| Field | Type | Units | Controller / Safety Usage |
| :--- | :--- | :--- | :--- |
| `drone_id` | `int` | `0..N-1` | Permanent logical drone index |
| `position` | `np.ndarray (3,)` | `m [x, y, z]` | EKF-smoothed 3D arena position for PID drift correction |
| `velocity` | `np.ndarray (3,)` | `m/s [vx, vy, vz]` | EKF-estimated 3D arena velocity for PID derivative damping |
| `status` | `str` | `"OK" \| "DEGRADED" \| "LOST"` | `"LOST"` (> 0.50 s) triggers immediate failsafe auto-land |
| `matched` | `bool` | `True / False` | `True` if updated by a camera detection on this frame |
| `time_since_update` | `float` | `seconds` | Elapsed time since last accepted camera measurement |
| `nis` | `float` | `dimensionless` | Normalized Innovation Squared ($D^2$) for telemetry logging |
| `low_confidence` | `bool` | `True / False` | Proximity / ambiguity warning flag |

---

## Verification & Benchmark Commands (Phases 8 & 9)

    # 1. Run 10-drone offline synthetic benchmark (Task 1 Line Wave or Task 2 Circular Wave)
    python -m vision_localization.run_offline --task circular --num-drones 10
    python -m vision_localization.run_offline --task line --num-drones 4

    # 2. Run automated 10-check verification table and save 4-panel plot to output/verification_dashboard.png
    python -m vision_localization.verify_and_plot

    # 3. Run full pytest suite (10/10 passing)
    python -m pytest vision_localization/verify_and_plot.py -v

---

## Hardware: WhyCon markers with a USB webcam (Lenovo FHD WC) (`whycon.py`, `camera.py`, `run_live.py`)

An ordinary RGB webcam has no depth. `whycon.py` gets the third coordinate from the apparent size of a
ring marker of known diameter fixed flat on each drone, then hands unlabelled 3D Arena points to the
unchanged `LocalizationPipeline` (IDs are locked on the launch pads).

    # 1. Print one marker per drone at 100 % scale and measure the black ring (whycon.outer_diameter_m)
    python -m vision_localization.whycon --make-marker marker.svg

    # 2. Check the camera really delivers 1280x720 at 30 fps
    python -m vision_localization.camera

    # 3. Intrinsics (once, autofocus off): calibrate_intrinsics_from_images() in calibration.py -> camera.K, dist_coeffs

    # 4. Extrinsics: lay >= 4 markers at measured Arena positions, copy the printed R and T into config.yaml
    python -m vision_localization.run_live --calibrate "0,0,0;3,0,0;3,3,0;0,3,0"

    # 5. Drones on their pads (start_positions), then track
    python -m vision_localization.run_live --show

    # Tests (rendered images, no camera needed)
    python -m pytest -q vision_localization/test_whycon.py

Requirements on the marker: matte print, flat, a white margin of at least 15 mm around the black ring,
and at least about 14 px across in the image. Settings live in the optional `whycon:` and `capture:`
sections of `config.yaml`.