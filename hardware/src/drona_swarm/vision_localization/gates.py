"""Three-stage validation gating: frame staleness, 3D arena bounds, and vectorized Mahalanobis gate."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

from vision_localization.config import (
    ArenaBoundsConfig,
    GatingConfig,
    LocalizationConfig,
    load_config,
)


@dataclass(frozen=True)
class GateResult:
    """Output of the three-stage validation gate for a single camera frame."""

    is_stale: bool                 # True if frame exceeded max_frame_staleness_s
    staleness_s: float             # Measured frame latency (now_ts - capture_ts) in seconds
    valid_points: np.ndarray       # Shape (M_valid, 3) in-bounds finite arena detections
    valid_indices: np.ndarray      # Shape (M_valid,) original row indices in raw input
    d2_matrix: np.ndarray          # Shape (N, M_valid) squared Mahalanobis distances D^2(i, j)
    stage1_mask: np.ndarray        # Shape (N, M_valid) bool mask where D^2 <= stage1_chi2_threshold
    stage2_mask: np.ndarray        # Shape (N, M_valid) bool mask where D^2 <= stage2_chi2_threshold


def is_frame_stale(
    capture_ts: float,
    now_ts: float,
    max_staleness_s: float,
) -> tuple[bool, float]:
    """Check whether a camera frame is outdated relative to the system clock.

    Returns (is_stale, staleness_s) where staleness_s = now_ts - capture_ts.
    Non-finite timestamps are immediately flagged as stale.
    """
    cap_t = float(capture_ts)
    cur_t = float(now_ts)
    if not (np.isfinite(cap_t) and np.isfinite(cur_t)):
        return True, float("inf")

    staleness_s = cur_t - cap_t
    return bool(staleness_s < -1e-6 or staleness_s > float(max_staleness_s)), float(staleness_s)


def filter_arena_bounds(
    points_arena: np.ndarray | Sequence[Sequence[float]],
    arena_bounds: ArenaBoundsConfig,
) -> tuple[np.ndarray, np.ndarray]:
    """Strip non-finite (NaN/Inf) rows and drop 3D points outside the configured arena box.

    Returns:
        valid_points: Contiguous float64 array of shape (M_valid, 3).
        valid_indices: int64 array of shape (M_valid,) mapping back to input row indices.
    """
    arr = np.asarray(points_arena, dtype=np.float64)
    if arr.size == 0:
        return np.empty((0, 3), dtype=np.float64), np.empty((0,), dtype=np.int64)

    if arr.ndim == 1:
        if arr.shape[0] != 3:
            raise ValueError(f"points_arena 1D array must have length 3, got shape {arr.shape}.")
        arr = arr.reshape(1, 3)
    elif arr.ndim != 2 or arr.shape[1] != 3:
        raise ValueError(f"points_arena must have shape (M, 3), got shape {arr.shape}.")

    finite_mask = np.all(np.isfinite(arr), axis=1)
    in_x = (arr[:, 0] >= arena_bounds.x_min) & (arr[:, 0] <= arena_bounds.x_max)
    in_y = (arr[:, 1] >= arena_bounds.y_min) & (arr[:, 1] <= arena_bounds.y_max)
    in_z = (arr[:, 2] >= arena_bounds.z_min) & (arr[:, 2] <= arena_bounds.z_max)

    keep_mask = finite_mask & in_x & in_y & in_z
    valid_indices = np.flatnonzero(keep_mask).astype(np.int64)
    valid_points = np.ascontiguousarray(arr[valid_indices], dtype=np.float64)
    return valid_points, valid_indices


def compute_mahalanobis_d2_matrix(
    pred_positions: np.ndarray,
    innovation_covs: np.ndarray,
    measurements: np.ndarray,
) -> np.ndarray:
    """Compute the (N, M) matrix of squared Mahalanobis distances D^2(i, j) in vectorized form.

    For each drone i in 0..N-1 and detection j in 0..M-1:
        y_{i,j} = z_j - x_pred_i
        D^2(i, j) = y_{i,j}^T @ S_i^{-1} @ y_{i,j}

    Uses batched `np.linalg.solve(S, Y)` across all N drones without explicit matrix inversion.
    """
    pred = np.asarray(pred_positions, dtype=np.float64)
    S = np.asarray(innovation_covs, dtype=np.float64)
    meas = np.asarray(measurements, dtype=np.float64)

    if pred.ndim != 2 or pred.shape[1] != 3:
        raise ValueError(f"pred_positions must have shape (N, 3), got {pred.shape}.")
    n_drones = pred.shape[0]

    if S.shape != (n_drones, 3, 3):
        raise ValueError(f"innovation_covs must have shape ({n_drones}, 3, 3), got {S.shape}.")

    if meas.size == 0:
        return np.empty((n_drones, 0), dtype=np.float64)
    if meas.ndim == 1:
        if meas.shape[0] != 3:
            raise ValueError(f"measurements 1D array must have length 3, got {meas.shape}.")
        meas = meas.reshape(1, 3)
    elif meas.ndim != 2 or meas.shape[1] != 3:
        raise ValueError(f"measurements must have shape (M, 3), got {meas.shape}.")

    # Pairwise innovation residuals y_{i,j} = z_j - x_pred_i -> shape (N, M, 3)
    residuals = meas[None, :, :] - pred[:, None, :]

    # Transpose per-drone residuals to (N, 3, M) so batched np.linalg.solve solves S_i @ X_i = Y_i
    rhs = np.swapaxes(residuals, 1, 2)
    S_reg = 0.5 * (S + np.swapaxes(S, -1, -2)) + (1e-9 * np.eye(3, dtype=np.float64))[None, :, :]
    sol = np.linalg.solve(S_reg, rhs)  # Shape (N, 3, M)

    # Dot product y_{i,j}^T @ (S_i^{-1} y_{i,j}) -> shape (N, M)
    d2 = np.einsum("nmi,nim->nm", residuals, sol)
    return np.maximum(d2, 0.0)


class ValidationGates:
    """Orchestrates timestamp staleness, 3D arena boundary filtering, and Mahalanobis gating."""

    def __init__(
        self,
        gating_cfg: GatingConfig,
        arena_bounds: ArenaBoundsConfig,
    ) -> None:
        self.gating_cfg = gating_cfg
        self.arena_bounds = arena_bounds

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> ValidationGates:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(gating_cfg=cfg.gating, arena_bounds=cfg.arena_bounds)

    def check_staleness(self, capture_ts: float, now_ts: float) -> tuple[bool, float]:
        """Return (is_stale, staleness_s) for a frame timestamp pair."""
        return is_frame_stale(
            capture_ts=capture_ts,
            now_ts=now_ts,
            max_staleness_s=self.gating_cfg.max_frame_staleness_s,
        )

    def filter_bounds(
        self,
        points_arena: np.ndarray | Sequence[Sequence[float]],
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return (valid_points, valid_indices) inside the 3D arena bounding box."""
        return filter_arena_bounds(points_arena=points_arena, arena_bounds=self.arena_bounds)

    def evaluate(
        self,
        points_arena: np.ndarray | Sequence[Sequence[float]],
        capture_ts: float,
        now_ts: float,
        pred_positions: np.ndarray,
        innovation_covs: np.ndarray,
    ) -> GateResult:
        """Run all 3 gating stages on a frame and return a structured GateResult."""
        stale, staleness_s = self.check_staleness(capture_ts=capture_ts, now_ts=now_ts)
        n_drones = int(np.asarray(pred_positions).shape[0])

        if stale:
            empty_pts = np.empty((0, 3), dtype=np.float64)
            empty_idx = np.empty((0,), dtype=np.int64)
            empty_d2 = np.empty((n_drones, 0), dtype=np.float64)
            empty_mask = np.empty((n_drones, 0), dtype=bool)
            return GateResult(
                is_stale=True,
                staleness_s=staleness_s,
                valid_points=empty_pts,
                valid_indices=empty_idx,
                d2_matrix=empty_d2,
                stage1_mask=empty_mask,
                stage2_mask=empty_mask,
            )

        valid_pts, valid_idx = self.filter_bounds(points_arena)
        d2_mat = compute_mahalanobis_d2_matrix(
            pred_positions=pred_positions,
            innovation_covs=innovation_covs,
            measurements=valid_pts,
        )
        stage1_mask = d2_mat <= self.gating_cfg.stage1_chi2_threshold
        stage2_mask = d2_mat <= self.gating_cfg.stage2_chi2_threshold

        return GateResult(
            is_stale=False,
            staleness_s=staleness_s,
            valid_points=valid_pts,
            valid_indices=valid_idx,
            d2_matrix=d2_mat,
            stage1_mask=stage1_mask,
            stage2_mask=stage2_mask,
        )
