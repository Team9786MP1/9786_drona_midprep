"""Automated pass/fail verification suite and 4-panel diagnostic plots for vision_localization."""

from __future__ import annotations

import copy
import logging
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Sequence

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

# Allow direct execution via `python vision_localization/verify_and_plot.py` as well as `-m` and `pytest`
if __package__ is None or __package__ == "":
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision_localization.config import DEFAULT_CONFIG_PATH, LocalizationConfig, load_config
from vision_localization.pipeline import LocalizationPipeline
from vision_localization.run_offline import (
    build_scaled_config,
    compute_circular_wave_state,
    compute_line_wave_state,
)

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class CheckResult:
    """Result of a single quantitative verification check."""

    name: str
    passed: bool
    detail: str


def _make_custom_config(
    num_drones: int = 4,
    start_positions: list[list[float]] | None = None,
    pos_noise_xy: float = 0.010,
    pos_noise_z: float = 0.010,
) -> LocalizationConfig:
    """Build an isolated LocalizationConfig for deterministic unit testing."""
    with DEFAULT_CONFIG_PATH.open("r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    data = copy.deepcopy(raw)
    data["mode"] = "sim"
    data["num_drones"] = int(num_drones)
    if start_positions is not None:
        data["start_positions"] = start_positions
    elif num_drones != len(data["start_positions"]):
        xs = np.linspace(0.40, 2.60, int(num_drones))
        data["start_positions"] = [[round(float(x), 6), 1.50, 0.0] for x in xs]
    data["arena_bounds"]["z_max"] = 3.05
    data["simulation"]["pos_noise_std_xy"] = float(pos_noise_xy)
    data["simulation"]["pos_noise_std_z"] = float(pos_noise_z)
    return LocalizationConfig.from_dict(data)


# =====================================================================
# 10 MANDATORY QUANTITATIVE VERIFICATION CHECKS (pytest + CLI compatible)
# =====================================================================


def check_line_and_circular_wave_accuracy() -> CheckResult:
    """Check 1: Task 1 (4-drone Y-axis Line Wave) & Task 2 (10-drone Z-axis Circular Wave) < 2 cm RMSE, 0 swaps."""
    rng = np.random.default_rng(101)
    fps = 30.0
    dt = 1.0 / fps

    # Task 1: 4-Drone Line Wave along Y-axis (1 cm noise)
    cfg_line = build_scaled_config(
        num_drones=4, task="line", seed=101, pos_noise_std_xy=0.010, pos_noise_std_z=0.010
    )
    pipe_line = LocalizationPipeline(cfg_line)
    pipe_line.lock_ids(cfg_line.start_positions, capture_ts=0.0)
    pos0_l, vel0_l, _ = compute_line_wave_state(0.0, num_drones=4)
    pipe_line.reset(position=pos0_l, capture_ts=0.0)
    pipe_line.tracker.X[:, 3:6] = vel0_l

    sq_err_line: list[np.ndarray] = []
    swaps_line = 0
    for step in range(1, 181):
        t = step * dt
        gt_pos, _, gt_acc = compute_line_wave_state(t, num_drones=4)
        meas = gt_pos + rng.normal(0.0, 0.010, size=gt_pos.shape)
        states = pipe_line.process_frame(meas[rng.permutation(4)], capture_ts=t, now_ts=t + 0.010, control_accel=gt_acc)
        est = np.array([states[i].position for i in range(4)])
        sq_err_line.append(np.sum((est - gt_pos) ** 2, axis=1))
        dmat = np.linalg.norm(est[:, None, :] - gt_pos[None, :, :], axis=-1)
        swaps_line += int(np.sum(np.argmin(dmat, axis=1) != np.arange(4)))

    rms_line = float(np.sqrt(np.mean(np.concatenate(sq_err_line))))

    # Task 2: 10-Drone Circular Wave with Z-axis oscillation (1 cm noise)
    cfg_circ = build_scaled_config(
        num_drones=10, task="circular", seed=102, pos_noise_std_xy=0.010, pos_noise_std_z=0.010
    )
    pipe_circ = LocalizationPipeline(cfg_circ)
    pipe_circ.lock_ids(cfg_circ.start_positions, capture_ts=0.0)
    pos0_c, vel0_c, _ = compute_circular_wave_state(0.0, num_drones=10)
    pipe_circ.reset(position=pos0_c, capture_ts=0.0)
    pipe_circ.tracker.X[:, 3:6] = vel0_c

    sq_err_circ: list[np.ndarray] = []
    swaps_circ = 0
    for step in range(1, 181):
        t = step * dt
        gt_pos, _, gt_acc = compute_circular_wave_state(t, num_drones=10)
        meas = gt_pos + rng.normal(0.0, 0.010, size=gt_pos.shape)
        states = pipe_circ.process_frame(meas[rng.permutation(10)], capture_ts=t, now_ts=t + 0.010, control_accel=gt_acc)
        est = np.array([states[i].position for i in range(10)])
        sq_err_circ.append(np.sum((est - gt_pos) ** 2, axis=1))
        dmat = np.linalg.norm(est[:, None, :] - gt_pos[None, :, :], axis=-1)
        swaps_circ += int(np.sum(np.argmin(dmat, axis=1) != np.arange(10)))

    rms_circ = float(np.sqrt(np.mean(np.concatenate(sq_err_circ))))
    passed = (rms_line < 0.020) and (rms_circ < 0.020) and (swaps_line == 0) and (swaps_circ == 0)
    detail = (
        f"Line(4) RMSE={rms_line*100:.2f}cm, swaps={swaps_line} | "
        f"Circ(10) RMSE={rms_circ*100:.2f}cm, swaps={swaps_circ} (< 2.00cm)"
    )
    return CheckResult("1. Line & Circular Wave (<2cm RMSE, 0 swaps)", passed, detail)


def check_short_dropout_recovery() -> CheckResult:
    """Check 2: 0.20s dropout transitions to DEGRADED, never LOST, and recovers cleanly to OK."""
    cfg = _make_custom_config(num_drones=4)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)

    fps = 30.0
    dt = 1.0 / fps
    statuses_during: list[str] = []

    for step in range(1, 31):
        t = step * dt
        pts = cfg.start_positions.copy()
        pts[:, 2] = 1.0
        if step == 1:
            pipe.reset(position=pts, capture_ts=0.0)
        # Drop Drone 0 for 6 frames = 0.20 s (steps 10..15)
        if 10 <= step <= 15:
            pts_in = pts[1:]
        else:
            pts_in = pts
        states = pipe.process_frame(pts_in, capture_ts=t, now_ts=t + 0.005)
        if 10 <= step <= 15:
            statuses_during.append(states[0].status)

    final_state = pipe.tracker.get_states()[0]
    never_lost = "LOST" not in statuses_during
    saw_degraded = "DEGRADED" in statuses_during
    recovered_ok = (final_state.status == "OK") and np.linalg.norm(final_state.position - [cfg.start_positions[0, 0], cfg.start_positions[0, 1], 1.0]) < 0.05
    passed = never_lost and saw_degraded and recovered_ok
    detail = f"statuses={set(statuses_during)}, final={final_state.status}, recovered={recovered_ok}"
    return CheckResult("2. Short Dropout (0.20s DEGRADED & recovery)", passed, detail)


def check_long_dropout_sticky_lost() -> CheckResult:
    """Check 3: 1.0s dropout becomes LOST within 0.50s + 1 frame and stays sticky LOST until reset()."""
    cfg = _make_custom_config(num_drones=4)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)

    fps = 30.0
    dt = 1.0 / fps
    pts = cfg.start_positions.copy()
    pts[:, 2] = 1.0
    pipe.reset(position=pts, capture_ts=0.0)

    lost_time: float | None = None
    # Hide Drone 0 from t = 0.033s to t = 1.033s (30 frames = 1.0s)
    for step in range(1, 31):
        t = step * dt
        states = pipe.process_frame(pts[1:], capture_ts=t, now_ts=t + 0.005)
        if states[0].status == "LOST" and lost_time is None:
            lost_time = t

    # Feed all 4 detections again for 10 frames: Drone 0 MUST remain LOST
    stayed_lost = True
    for step in range(31, 41):
        t = step * dt
        states = pipe.process_frame(pts, capture_ts=t, now_ts=t + 0.005)
        if states[0].status != "LOST":
            stayed_lost = False

    # Explicit reset must restore Drone 0 to OK
    pipe.reset(drone_id=0, position=pts[0], capture_ts=41 * dt)
    restored_ok = pipe.tracker.get_states()[0].status == "OK"

    within_limit = lost_time is not None and (0.50 < lost_time <= 0.50 + dt + 1e-6)
    passed = within_limit and stayed_lost and restored_ok
    detail = f"lost_at={lost_time:.3f}s (limit <= {0.50+dt:.3f}s), sticky={stayed_lost}, reset_ok={restored_ok}"
    return CheckResult("3. Long Dropout (1.0s sticky LOST & reset)", passed, detail)


def check_stale_frame_rejection() -> CheckResult:
    """Check 4: Stale frame (now_ts - capture_ts > 0.150s) is rejected and all active trackers coast."""
    cfg = _make_custom_config(num_drones=4)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)

    is_stale, staleness_s = pipe.gates.check_staleness(capture_ts=1.00, now_ts=1.20)
    states = pipe.process_frame(cfg.start_positions, capture_ts=1.00, now_ts=1.20)  # 200 ms age > 150 ms
    all_coasted = all(not s.matched for s in states.values())
    passed = is_stale and all_coasted
    detail = f"is_stale={is_stale} ({staleness_s*1000:.0f} ms), all_coasted={all_coasted}"
    return CheckResult("4. Stale Frame Rejection (> 150 ms)", passed, detail)


def check_out_of_arena_rejection() -> CheckResult:
    """Check 5: Out-of-arena detections (floor & > 3.05m ceiling) are stripped before association."""
    cfg = _make_custom_config(num_drones=4)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)

    outliers = np.array([[-0.5, 1.5, 1.0], [3.5, 1.5, 1.0], [1.5, 1.5, 3.25], [1.5, 1.5, -0.5]], dtype=np.float64)
    mixed = np.vstack((cfg.start_positions, outliers))
    valid_pts, _ = pipe.gates.filter_bounds(mixed)
    states = pipe.process_frame(mixed, capture_ts=0.033, now_ts=0.040)

    valid_cnt = int(valid_pts.shape[0])
    all_matched = all(s.matched for s in states.values())
    passed = (valid_cnt == 4) and all_matched
    detail = f"input_pts={mixed.shape[0]}, valid_in_arena={valid_cnt}, matched_drones={sum(s.matched for s in states.values())}"
    return CheckResult("5. Out-of-Arena & 3.05m Ceiling Gate", passed, detail)


def check_false_detections_blocked() -> CheckResult:
    """Check 6: In-arena false detections (clutter ghosts) are blocked by Mahalanobis gate."""
    cfg = _make_custom_config(num_drones=4)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)
    pts = cfg.start_positions.copy()
    pts[:, 2] = 1.0
    pipe.reset(position=pts, capture_ts=0.0)

    # Hide Drone 0 and place a false ghost 0.80 m away inside arena bounds
    ghost = np.array([[1.50, 1.50, 2.20]], dtype=np.float64)
    frame_pts = np.vstack((pts[1:], ghost))
    states = pipe.process_frame(frame_pts, capture_ts=0.033, now_ts=0.040)

    drone0_unmatched = not states[0].matched
    drone0_pos_uncorrupted = np.linalg.norm(states[0].position - pts[0]) < 1e-6
    passed = drone0_unmatched and drone0_pos_uncorrupted
    detail = f"drone0_matched_ghost={states[0].matched}, pos_shift={np.linalg.norm(states[0].position - pts[0]):.2e}m"
    return CheckResult("6. False Detections Blocked (Mahalanobis Gate)", passed, detail)


def check_close_approach_15cm_stress() -> CheckResult:
    """Check 7: Two drones passing within MoM minimum 15 cm separation have 0 ID swaps and flag low_confidence."""
    starts = [[1.00, 1.30, 0.0], [1.00, 1.70, 0.0], [2.20, 0.80, 0.0], [2.20, 2.20, 0.0]]
    cfg = _make_custom_config(num_drones=4, start_positions=starts)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)

    fps = 30.0
    dt = 1.0 / fps
    swaps = 0
    flagged_low_conf = False
    min_sep_observed = 999.0

    for step in range(0, 61):
        t = step * dt
        # Drone 0 and Drone 1 smoothly approach from 40 cm to 15 cm separation at t = 1.0 s, then separate
        alpha = np.sin(np.pi * t / 2.0) ** 2  # 0 -> 1 -> 0 over 2 seconds
        half_gap = 0.20 - 0.125 * alpha       # half_gap reaches 0.075 m -> 0.150 m (15 cm) total separation
        gt = np.array(
            [
                [1.00 + 0.30 * t, 1.50 - half_gap, 1.00],
                [1.00 + 0.30 * t, 1.50 + half_gap, 1.00],
                [2.20, 0.80, 1.00],
                [2.20, 2.20, 1.00],
            ],
            dtype=np.float64,
        )
        if step == 0:
            pipe.reset(position=gt, capture_ts=0.0)
            continue

        sep = float(np.linalg.norm(gt[0] - gt[1]))
        min_sep_observed = min(min_sep_observed, sep)
        states = pipe.process_frame(gt, capture_ts=t, now_ts=t + 0.005)
        if states[0].low_confidence or states[1].low_confidence:
            flagged_low_conf = True

        est = np.array([states[i].position for i in range(4)])
        dmat = np.linalg.norm(est[:, None, :] - gt[None, :, :], axis=-1)
        swaps += int(np.sum(np.argmin(dmat, axis=1) != np.arange(4)))

    passed = (swaps == 0) and flagged_low_conf and np.isclose(min_sep_observed, 0.15, atol=0.005)
    detail = f"min_sep={min_sep_observed*100:.1f}cm, swaps={swaps}, low_confidence_flagged={flagged_low_conf}"
    return CheckResult("7. Close-Approach Stress (15 cm MoM limit)", passed, detail)


def check_shuffled_order_invariance() -> CheckResult:
    """Check 8: Shuffled detection row order produces bit-for-bit identical trajectories to unshuffled."""
    cfg = _make_custom_config(num_drones=4)
    pipe_a = LocalizationPipeline(cfg)
    pipe_b = LocalizationPipeline(cfg)
    pipe_a.lock_ids(cfg.start_positions, capture_ts=0.0)
    pipe_b.lock_ids(cfg.start_positions, capture_ts=0.0)

    rng = np.random.default_rng(77)
    pos0, vel0, _ = compute_line_wave_state(0.0, num_drones=4)
    pipe_a.reset(position=pos0, capture_ts=0.0)
    pipe_b.reset(position=pos0, capture_ts=0.0)
    pipe_a.tracker.X[:, 3:6] = vel0
    pipe_b.tracker.X[:, 3:6] = vel0

    max_diff = 0.0
    for step in range(1, 61):
        t = step / 30.0
        gt, _, acc = compute_line_wave_state(t, num_drones=4)
        noisy = gt + rng.normal(0.0, 0.008, size=gt.shape)
        shuffled = noisy[rng.permutation(4)]

        sa = pipe_a.process_frame(noisy, capture_ts=t, now_ts=t + 0.01, control_accel=acc)
        sb = pipe_b.process_frame(shuffled, capture_ts=t, now_ts=t + 0.01, control_accel=acc)
        for i in range(4):
            diff = float(np.max(np.abs(sa[i].position - sb[i].position)))
            max_diff = max(max_diff, diff)

    passed = max_diff < 1e-12
    detail = f"max_position_diff={max_diff:.2e} m"
    return CheckResult("8. Shuffled Detection Order Invariance", passed, detail)


def check_edge_cases_and_fps_consistency() -> CheckResult:
    """Check 9: M=0, M<N, M>N, N=1, NaN/Inf, dt<=0, large dt, and 30 vs 60 FPS watchdog consistency."""
    # Single drone N=1
    cfg1 = _make_custom_config(num_drones=1, start_positions=[[1.5, 1.5, 0.0]])
    pipe1 = LocalizationPipeline(cfg1)
    pipe1.lock_ids(cfg1.start_positions, capture_ts=0.0)
    s_n1 = pipe1.process_frame([[1.5, 1.5, 0.02]], capture_ts=0.033, now_ts=0.040)
    ok_n1 = len(s_n1) == 1 and s_n1[0].matched

    # M=0, M<N, M>N, NaN/Inf, dt=0, dt<0, large dt on N=4
    cfg4 = _make_custom_config(num_drones=4)
    pipe4 = LocalizationPipeline(cfg4)
    pipe4.lock_ids(cfg4.start_positions, capture_ts=0.0)

    s_m0 = pipe4.process_frame(np.empty((0, 3)), capture_ts=0.033, now_ts=0.040)
    s_mlt = pipe4.process_frame(cfg4.start_positions[:2], capture_ts=0.066, now_ts=0.070)
    s_mgt = pipe4.process_frame(np.vstack((cfg4.start_positions, [[1.5, 1.5, 2.0]])), capture_ts=0.100, now_ts=0.105)
    s_nan = pipe4.process_frame(np.vstack((cfg4.start_positions, [[np.nan, 1.0, 1.0], [np.inf, 1.0, 1.0]])), capture_ts=0.133, now_ts=0.140)
    s_dt0 = pipe4.process_frame(cfg4.start_positions, capture_ts=0.133, now_ts=0.140)   # repeated timestamp dt = 0
    s_dtneg = pipe4.process_frame(cfg4.start_positions, capture_ts=0.120, now_ts=0.140) # out-of-order dt < 0
    s_dtbig = pipe4.process_frame(cfg4.start_positions, capture_ts=2.500, now_ts=2.510) # large dt gap

    finite_all = all(
        np.all(np.isfinite(s.position)) and np.all(np.isfinite(s.velocity))
        for st_dict in (s_m0, s_mlt, s_mgt, s_nan, s_dt0, s_dtneg, s_dtbig)
        for s in st_dict.values()
    )

    # 30 FPS vs 60 FPS time-based watchdog consistency at t = 0.30s (DEGRADED) and t = 0.60s (LOST)
    p30 = LocalizationPipeline(_make_custom_config(num_drones=4))
    p60 = LocalizationPipeline(_make_custom_config(num_drones=4))
    p30.lock_ids(cfg4.start_positions, capture_ts=0.0)
    p60.lock_ids(cfg4.start_positions, capture_ts=0.0)

    for k in range(1, 10):  # 9 steps @ 30 FPS = 0.30s
        t = k / 30.0
        st30_deg = p30.process_frame(np.empty((0, 3)), capture_ts=t, now_ts=t)
    for k in range(1, 19):  # 18 steps @ 60 FPS = 0.30s
        t = k / 60.0
        st60_deg = p60.process_frame(np.empty((0, 3)), capture_ts=t, now_ts=t)

    for k in range(10, 19):  # 18 steps @ 30 FPS = 0.60s
        t = k / 30.0
        st30_lost = p30.process_frame(np.empty((0, 3)), capture_ts=t, now_ts=t)
    for k in range(19, 37):  # 36 steps @ 60 FPS = 0.60s
        t = k / 60.0
        st60_lost = p60.process_frame(np.empty((0, 3)), capture_ts=t, now_ts=t)

    fps_match = (st30_deg[0].status == "DEGRADED" == st60_deg[0].status) and (
        st30_lost[0].status == "LOST" == st60_lost[0].status
    )

    passed = ok_n1 and finite_all and fps_match
    detail = f"N1={ok_n1}, finite_all_edges={finite_all}, 30v60_FPS_watchdog={fps_match}"
    return CheckResult("9. Edge Cases (M=0, M<N, M>N, NaN, dt<=0, 30v60 FPS)", passed, detail)


def check_runtime_10_drones_15_detections() -> CheckResult:
    """Check 10: Full process_frame step for 10 drones and 15 detections completes well under 5.0 ms."""
    cfg = build_scaled_config(num_drones=10, task="circular", seed=55)
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)
    pos0, vel0, _ = compute_circular_wave_state(0.0, num_drones=10)
    pipe.reset(position=pos0, capture_ts=0.0)
    pipe.tracker.X[:, 3:6] = vel0

    rng = np.random.default_rng(55)
    clutter = rng.uniform([0.2, 0.2, 0.3], [2.8, 2.8, 2.5], size=(5, 3))
    runtimes_ms: list[float] = []

    for step in range(1, 101):
        t = step / 30.0
        gt, _, acc = compute_circular_wave_state(t, num_drones=10)
        pts_15 = np.vstack((gt + rng.normal(0.0, 0.01, size=gt.shape), clutter))
        t0 = time.perf_counter()
        pipe.process_frame(pts_15, capture_ts=t, now_ts=t + 0.01, control_accel=acc)
        runtimes_ms.append((time.perf_counter() - t0) * 1000.0)

    mean_ms = float(np.mean(runtimes_ms[5:]))
    p99_ms = float(np.percentile(runtimes_ms[5:], 99))
    passed = (mean_ms < 5.0) and (p99_ms < 5.0)
    detail = f"mean={mean_ms:.3f} ms, p99={p99_ms:.3f} ms (limit < 5.0 ms)"
    return CheckResult("10. Runtime (10 drones, 15 detections < 5 ms)", passed, detail)


# =====================================================================
# PYTEST TEST FUNCTIONS
# =====================================================================


def test_1_line_and_circular_wave_accuracy() -> None:
    res = check_line_and_circular_wave_accuracy()
    assert res.passed, res.detail


def test_2_short_dropout_recovery() -> None:
    res = check_short_dropout_recovery()
    assert res.passed, res.detail


def test_3_long_dropout_sticky_lost() -> None:
    res = check_long_dropout_sticky_lost()
    assert res.passed, res.detail


def test_4_stale_frame_rejection() -> None:
    res = check_stale_frame_rejection()
    assert res.passed, res.detail


def test_5_out_of_arena_rejection() -> None:
    res = check_out_of_arena_rejection()
    assert res.passed, res.detail


def test_6_false_detections_blocked() -> None:
    res = check_false_detections_blocked()
    assert res.passed, res.detail


def test_7_close_approach_15cm_stress() -> None:
    res = check_close_approach_15cm_stress()
    assert res.passed, res.detail


def test_8_shuffled_order_invariance() -> None:
    res = check_shuffled_order_invariance()
    assert res.passed, res.detail


def test_9_edge_cases_and_fps_consistency() -> None:
    res = check_edge_cases_and_fps_consistency()
    assert res.passed, res.detail


def test_10_runtime_10_drones_15_detections() -> None:
    res = check_runtime_10_drones_15_detections()
    assert res.passed, res.detail


# =====================================================================
# 4-PANEL DIAGNOSTIC PLOT GENERATOR (SAVES TO relative `output/`)
# =====================================================================


def generate_diagnostic_plots(output_dir: str | Path = "output") -> Path:
    """Run a 4-drone circular wave scenario with scheduled dropouts and save a 4-panel PNG plot."""
    out_path = Path(output_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    fig_file = out_path / "verification_dashboard.png"

    cfg = build_scaled_config(
        num_drones=4, task="circular", seed=42, pos_noise_std_xy=0.010, pos_noise_std_z=0.015
    )
    pipe = LocalizationPipeline(cfg)
    pipe.lock_ids(cfg.start_positions, capture_ts=0.0)
    pos0, vel0, _ = compute_circular_wave_state(0.0, num_drones=4, radius=0.90)
    pipe.reset(position=pos0, capture_ts=0.0)
    pipe.tracker.X[:, 3:6] = vel0

    rng = np.random.default_rng(42)
    fps = 30.0
    dt = 1.0 / fps
    num_steps = 240  # 8.0 seconds

    times = np.zeros(num_steps)
    gt_hist = np.zeros((num_steps, 4, 3))
    est_hist = np.zeros((num_steps, 4, 3))
    err_hist = np.zeros((num_steps, 4))
    status_hist = np.zeros((num_steps, 4), dtype=np.int64)  # 0=OK, 1=DEGRADED, 2=LOST
    nis_hist = np.zeros((num_steps, 4))

    status_map = {"OK": 0, "DEGRADED": 1, "LOST": 2}
    # Inject a 0.23s short dropout on Drone 1 at t=[2.5s, 2.73s] and a 0.65s long dropout on Drone 3 at t=[5.5s, 6.15s]
    short_drop_window = (75, 82)
    long_drop_window = (165, 200)

    for idx in range(num_steps):
        step = idx + 1
        t = step * dt
        times[idx] = t
        gt, _, acc = compute_circular_wave_state(t, num_drones=4, radius=0.90)
        gt_hist[idx] = gt

        noisy = gt + rng.normal(0.0, [0.010, 0.010, 0.015], size=gt.shape)
        keep = [0, 1, 2, 3]
        if short_drop_window[0] <= step <= short_drop_window[1]:
            keep.remove(1)
        if long_drop_window[0] <= step <= long_drop_window[1]:
            keep.remove(3)

        frame_pts = noisy[keep]
        states = pipe.process_frame(frame_pts, capture_ts=t, now_ts=t + 0.010, control_accel=acc)

        for i in range(4):
            est_hist[idx, i] = states[i].position
            err_hist[idx, i] = float(np.linalg.norm(states[i].position - gt[i]))
            status_hist[idx, i] = status_map[states[i].status]
            nis_hist[idx, i] = states[i].nis

    fig, axes = plt.subplots(2, 2, figsize=(14, 10), dpi=140)
    colors = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728"]

    # Panel 1: Top-down XY Trajectories (Truth vs Estimate)
    ax0 = axes[0, 0]
    for i in range(4):
        ax0.plot(gt_hist[:, i, 0], gt_hist[:, i, 1], "--", color=colors[i], alpha=0.6, label=f"Drone {i} Truth")
        ax0.plot(est_hist[:, i, 0], est_hist[:, i, 1], "-", color=colors[i], linewidth=1.6, label=f"Drone {i} EKF")
    ax0.set_title("1. Top-Down XY Trajectories (Truth vs. EKF Estimate)")
    ax0.set_xlabel("Arena X (m)")
    ax0.set_ylabel("Arena Y (m)")
    ax0.set_xlim(0.0, 3.0)
    ax0.set_ylim(0.0, 3.0)
    ax0.set_aspect("equal")
    ax0.grid(True, alpha=0.3)
    ax0.legend(loc="upper right", fontsize=8, ncol=2)

    # Panel 2: 3D Position Error vs Time with Dropout Windows Shaded
    ax1 = axes[0, 1]
    for i in range(4):
        ax1.plot(times, err_hist[:, i] * 100.0, color=colors[i], linewidth=1.4, label=f"Drone {i}")
    ax1.axvspan(short_drop_window[0] * dt, short_drop_window[1] * dt, color="gold", alpha=0.28, label="D1 Short Dropout")
    ax1.axvspan(long_drop_window[0] * dt, long_drop_window[1] * dt, color="salmon", alpha=0.25, label="D3 Long Dropout")
    ax1.axhline(2.0, color="black", linestyle=":", linewidth=1.0, label="2.0 cm Target")
    ax1.set_title("2. 3D Position Error Over Time (with Shaded Dropouts)")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("3D Error (cm)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", fontsize=8)

    # Panel 3: Watchdog Status Timeline per Drone
    ax2 = axes[1, 0]
    for i in range(4):
        ax2.step(times, status_hist[:, i] + i * 0.06, where="post", color=colors[i], linewidth=1.6, label=f"Drone {i}")
    ax2.set_yticks([0, 1, 2])
    ax2.set_yticklabels(["OK", "DEGRADED", "LOST (Sticky)"])
    ax2.set_title("3. Watchdog Health Status Timeline per Drone")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Watchdog Status")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left", fontsize=8)

    # Panel 4: Normalized Innovation Squared (NIS / D^2) Over Time
    ax3 = axes[1, 1]
    for i in range(4):
        ax3.plot(times, nis_hist[:, i], color=colors[i], linewidth=1.1, alpha=0.85, label=f"Drone {i} NIS")
    ax3.axhline(cfg.gating.stage1_chi2_threshold, color="green", linestyle="--", linewidth=1.1, label="Stage 1 Gate (7.815)")
    ax3.axhline(cfg.gating.stage2_chi2_threshold, color="red", linestyle=":", linewidth=1.1, label="Stage 2 Gate (16.266)")
    ax3.set_title("4. Normalized Innovation Squared (NIS) vs. 3-DOF Chi-Square Gates")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("NIS ($D^2$)")
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="upper right", fontsize=8)

    fig.suptitle("Vision Localization — Automated Verification & Diagnostic Dashboard", fontsize=14, fontweight="bold")
    fig.tight_layout()
    fig.savefig(fig_file)
    plt.close(fig)
    return fig_file


def run_all_checks(output_dir: str | Path = "output") -> int:
    """Execute all 10 verification checks, generate diagnostic plots, and print a PASS/FAIL table."""
    checks: Sequence[Callable[[], CheckResult]] = (
        check_line_and_circular_wave_accuracy,
        check_short_dropout_recovery,
        check_long_dropout_sticky_lost,
        check_stale_frame_rejection,
        check_out_of_arena_rejection,
        check_false_detections_blocked,
        check_close_approach_15cm_stress,
        check_shuffled_order_invariance,
        check_edge_cases_and_fps_consistency,
        check_runtime_10_drones_15_detections,
    )

    results = [fn() for fn in checks]
    plot_path = generate_diagnostic_plots(output_dir=output_dir)

    logger.info("=" * 92)
    logger.info("%-46s | %-6s | %s", "VERIFICATION CHECK", "STATUS", "DIAGNOSTIC DETAIL")
    logger.info("-" * 92)
    all_passed = True
    for r in results:
        tag = "PASS" if r.passed else "FAIL"
        if not r.passed:
            all_passed = False
        logger.info("%-46s | [%-4s] | %s", r.name, tag, r.detail)
    logger.info("-" * 92)
    logger.info("Diagnostic 4-panel plot saved to: %s", plot_path.as_posix())
    logger.info("OVERALL VERDICT: %s (%d/%d checks passed)", "ALL PASS" if all_passed else "FAILED",
                sum(r.passed for r in results), len(results))
    logger.info("=" * 92)

    return 0 if all_passed else 1


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    raise SystemExit(run_all_checks())