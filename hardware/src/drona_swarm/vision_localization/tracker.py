"""Vectorized 6-DOF constant-velocity Kalman/EKF tracker and time-based health watchdog."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Callable, Mapping, Sequence

import numpy as np

from vision_localization.config import LocalizationConfig, TrackerConfig, load_config


class TrackStatus(str, Enum):
    """Per-drone localization health status."""

    OK = "OK"
    DEGRADED = "DEGRADED"
    LOST = "LOST"


@dataclass(frozen=True)
class DroneState:
    """Validated per-frame state estimate and health diagnostics for a single drone."""

    drone_id: int
    position: np.ndarray        # Shape (3,), float64 [x, y, z] in meters (Arena Frame)
    velocity: np.ndarray        # Shape (3,), float64 [vx, vy, vz] in m/s (Arena Frame)
    status: str                 # "OK", "DEGRADED", or "LOST"
    matched: bool               # True if updated by a valid camera detection in this frame
    time_since_update: float    # Elapsed time (seconds) since last accepted measurement
    nis: float                  # Normalized Innovation Squared (D^2) for this frame
    low_confidence: bool        # True if association margin was tight or neighbor was close


class VectorizedDroneTracker:
    """Batched 6-state constant-velocity EKF for N drones with Joseph update and sticky watchdog.

    State vector per drone: x_i = [x, y, z, vx, vy, vz]^T (meters, m/s).
    All N drones are stored in contiguous arrays:
        self.X : shape (N, 6), dtype float64
        self.P : shape (N, 6, 6), dtype float64

    Note on EKF vs Linear KF:
    With a constant-velocity kinematic model and direct 3D Cartesian position measurements
    (z = [x, y, z]^T), the state transition Jacobian F(dt) and measurement Jacobian H are
    linear matrices, making this filter mathematically a linear Kalman filter. It is
    structured in explicit EKF form (with pluggable nonlinear measurement_fn h(x) and
    measurement_jacobian H(x) hooks) so nonlinear camera-ray or drag models can be
    attached without altering the batched update pipeline.
    """

    def __init__(
        self,
        num_drones: int,
        tracker_cfg: TrackerConfig,
        start_positions: np.ndarray | Sequence[Sequence[float]] | None = None,
        measurement_fn: Callable[[np.ndarray], np.ndarray] | None = None,
        measurement_jacobian_fn: Callable[[np.ndarray], np.ndarray] | None = None,
    ) -> None:
        if num_drones < 1:
            raise ValueError(f"num_drones must be >= 1, got {num_drones}.")
        self.num_drones = int(num_drones)
        self.cfg = tracker_cfg

        # Linear measurement matrix H (3, 6) observing [x, y, z]
        self.H = np.zeros((3, 6), dtype=np.float64)
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        self.H[2, 2] = 1.0

        # Nonlinear EKF hooks (default to linear Cartesian observation h(X) = X @ H.T)
        self._measurement_fn = measurement_fn
        self._measurement_jacobian_fn = measurement_jacobian_fn

        # Anisotropic measurement noise covariance R_meas (3, 3)
        r_xy = float(self.cfg.sigma_meas_xy) ** 2
        r_z = float(self.cfg.sigma_meas_z) ** 2
        self.R_meas = np.diag([r_xy, r_xy, r_z]).astype(np.float64)

        # Batched state X (N, 6) and covariance P (N, 6, 6)
        self.X = np.zeros((self.num_drones, 6), dtype=np.float64)
        self.P = np.zeros((self.num_drones, 6, 6), dtype=np.float64)

        # Per-drone watchdog state
        self.time_since_update = np.zeros(self.num_drones, dtype=np.float64)
        self.missed_frames = np.zeros(self.num_drones, dtype=np.int64)
        self.status: list[str] = [TrackStatus.OK.value for _ in range(self.num_drones)]
        self.last_matched = np.zeros(self.num_drones, dtype=bool)
        self.last_nis = np.zeros(self.num_drones, dtype=np.float64)
        self.last_low_confidence = np.zeros(self.num_drones, dtype=bool)
        self.last_capture_ts: float | None = None

        init_pos = (
            np.asarray(start_positions, dtype=np.float64)
            if start_positions is not None
            else np.zeros((self.num_drones, 3), dtype=np.float64)
        )
        self._default_start_positions = init_pos.copy()
        self.reset(position=init_pos)

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> VectorizedDroneTracker:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(
            num_drones=cfg.num_drones,
            tracker_cfg=cfg.tracker,
            start_positions=cfg.start_positions,
        )

    def _build_initial_cov(self) -> np.ndarray:
        """Construct the initial (6, 6) state covariance matrix P_0."""
        p_pos = float(self.cfg.init_pos_std) ** 2
        p_vel = float(self.cfg.init_vel_std) ** 2
        return np.diag([p_pos, p_pos, p_pos, p_vel, p_vel, p_vel]).astype(np.float64)

    def build_F(self, dt: float) -> np.ndarray:
        """Build the (6, 6) constant-velocity state transition Jacobian F(dt)."""
        F = np.eye(6, dtype=np.float64)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt
        return F

    def build_Q(self, dt: float) -> np.ndarray:
        """Build the (6, 6) continuous-time white-noise acceleration process covariance Q(dt)."""
        dt2 = dt * dt
        dt3 = 0.5 * dt2 * dt
        dt4 = 0.25 * dt2 * dt2
        q_diag = np.array(
            [
                self.cfg.sigma_accel_xy**2,
                self.cfg.sigma_accel_xy**2,
                self.cfg.sigma_accel_z**2,
            ],
            dtype=np.float64,
        )
        Q = np.zeros((6, 6), dtype=np.float64)
        Q[:3, :3] = np.diag(dt4 * q_diag)
        Q[:3, 3:] = np.diag(dt3 * q_diag)
        Q[3:, :3] = np.diag(dt3 * q_diag)
        Q[3:, 3:] = np.diag(dt2 * q_diag)
        return Q

    def reset(
        self,
        drone_id: int | None = None,
        position: np.ndarray | Sequence[float] | Sequence[Sequence[float]] | None = None,
        capture_ts: float | None = None,
    ) -> None:
        """Reset either a single drone tracker (clearing sticky LOST) or all N trackers."""
        p0 = self._build_initial_cov()

        if drone_id is not None:
            idx = int(drone_id)
            if idx < 0 or idx >= self.num_drones:
                raise ValueError(f"drone_id must be in 0..{self.num_drones - 1}, got {idx}.")
            if position is None:
                pos_vec = self._default_start_positions[idx]
            else:
                pos_vec = np.asarray(position, dtype=np.float64).reshape(3)
                if not np.all(np.isfinite(pos_vec)):
                    raise ValueError("Reset position must contain finite coordinates.")

            self.X[idx, :3] = pos_vec
            self.X[idx, 3:] = 0.0
            self.P[idx] = p0
            self.time_since_update[idx] = 0.0
            self.missed_frames[idx] = 0
            self.status[idx] = TrackStatus.OK.value
            self.last_matched[idx] = False
            self.last_nis[idx] = 0.0
            self.last_low_confidence[idx] = False
            if capture_ts is not None:
                self.last_capture_ts = float(capture_ts)
            return

        # Full swarm reset
        if position is None:
            pos_arr = self._default_start_positions.copy()
        else:
            pos_arr = np.asarray(position, dtype=np.float64)
            if pos_arr.shape != (self.num_drones, 3):
                raise ValueError(
                    f"Full reset position must have shape ({self.num_drones}, 3), got {pos_arr.shape}."
                )
            if not np.all(np.isfinite(pos_arr)):
                raise ValueError("Full reset positions must be finite.")
            self._default_start_positions = pos_arr.copy()

        self.X[:, :3] = pos_arr
        self.X[:, 3:] = 0.0
        self.P[:] = p0[None, :, :]
        self.time_since_update.fill(0.0)
        self.missed_frames.fill(0)
        self.status = [TrackStatus.OK.value for _ in range(self.num_drones)]
        self.last_matched.fill(False)
        self.last_nis.fill(0.0)
        self.last_low_confidence.fill(False)
        self.last_capture_ts = float(capture_ts) if capture_ts is not None else None

    def predict_dt(
        self,
        dt: float,
        control_accel: np.ndarray | None = None,
    ) -> None:
        """Advance state X and covariance P across all N drones by elapsed time dt (seconds)."""
        dt_val = float(dt)
        if not np.isfinite(dt_val) or dt_val < 0.0:
            raise ValueError(f"predict_dt requires a finite non-negative dt, got {dt_val}.")

        if dt_val == 0.0:
            return

        # Advance watchdog timers by the true elapsed time
        self.time_since_update += dt_val

        # Clamp kinematic integration step to [min_dt_s, max_dt_s] so P remains well-conditioned
        dt_kin = float(np.clip(dt_val, self.cfg.min_dt_s, self.cfg.max_dt_s))
        F = self.build_F(dt_kin)
        Q = self.build_Q(dt_kin)

        active_mask = np.array([s != TrackStatus.LOST.value for s in self.status], dtype=bool)
        if np.any(active_mask):
            self.X[active_mask] = self.X[active_mask] @ F.T

            if control_accel is not None:
                acc = np.asarray(control_accel, dtype=np.float64)
                if acc.shape != (self.num_drones, 3):
                    raise ValueError(
                        f"control_accel must have shape ({self.num_drones}, 3), got {acc.shape}."
                    )
                self.X[active_mask, :3] += 0.5 * (dt_kin**2) * acc[active_mask]
                self.X[active_mask, 3:] += dt_kin * acc[active_mask]

            P_active = self.P[active_mask]
            P_pred = (F[None, :, :] @ P_active @ F.T[None, :, :]) + Q[None, :, :]
            P_pred = 0.5 * (P_pred + np.swapaxes(P_pred, -1, -2))
            P_pred += (1e-9 * np.eye(6, dtype=np.float64))[None, :, :]
            self.P[active_mask] = P_pred

        # Freeze velocity of LOST drones so their last known position does not drift away
        lost_mask = ~active_mask
        if np.any(lost_mask):
            self.X[lost_mask, 3:] = 0.0

    def predict(
        self,
        capture_ts: float,
        control_accel: np.ndarray | None = None,
    ) -> float:
        """Predict all trackers forward to capture_ts. Returns elapsed dt in seconds.

        If capture_ts is older than last_capture_ts (out-of-order frame), returns negative dt
        without mutating filter state.
        """
        cap_t = float(capture_ts)
        if not np.isfinite(cap_t):
            raise ValueError(f"capture_ts must be finite, got {capture_ts}.")

        if self.last_capture_ts is None:
            self.last_capture_ts = cap_t
            return 0.0

        dt = cap_t - self.last_capture_ts
        if dt < 0.0:
            return float(dt)

        self.last_capture_ts = cap_t
        self.predict_dt(dt, control_accel=control_accel)
        return float(dt)

    def get_innovation_matrices(self) -> tuple[np.ndarray, np.ndarray]:
        """Compute predicted positions (N, 3) and innovation covariances S (N, 3, 3) in batch."""
        if self._measurement_fn is not None:
            z_pred = np.asarray(self._measurement_fn(self.X), dtype=np.float64)
        else:
            z_pred = self.X[:, :3].copy()

        if self._measurement_jacobian_fn is not None:
            H_batch = np.asarray(self._measurement_jacobian_fn(self.X), dtype=np.float64)
            S = (H_batch @ self.P @ np.swapaxes(H_batch, -1, -2)) + self.R_meas[None, :, :]
        else:
            S = self.P[:, :3, :3] + self.R_meas[None, :, :]

        S = 0.5 * (S + np.swapaxes(S, -1, -2)) + (1e-9 * np.eye(3, dtype=np.float64))[None, :, :]
        return z_pred, S

    def _refresh_watchdog_for_unmatched(self, unmatched_indices: Sequence[int] | np.ndarray) -> None:
        """Update time-based health status for drones not matched in the current frame.

        LOST is sticky: once a drone enters LOST, it remains LOST until reset() is called.
        """
        for idx in unmatched_indices:
            i = int(idx)
            self.missed_frames[i] += 1
            self.last_matched[i] = False
            self.last_nis[i] = 0.0

            if self.status[i] == TrackStatus.LOST.value:
                self.X[i, 3:] = 0.0
                continue

            tsu = float(self.time_since_update[i])
            if tsu > self.cfg.lost_timeout_s:
                self.status[i] = TrackStatus.LOST.value
                self.X[i, 3:] = 0.0
            elif tsu > self.cfg.ok_timeout_s:
                self.status[i] = TrackStatus.DEGRADED.value
            else:
                self.status[i] = TrackStatus.OK.value

    def mark_all_unmatched(
        self,
        low_confidence_ids: set[int] | Sequence[int] | None = None,
    ) -> dict[int, DroneState]:
        """Advance watchdog when a frame is stale or has 0 matched detections."""
        self.last_low_confidence.fill(False)
        if low_confidence_ids is not None:
            for d_id in low_confidence_ids:
                if 0 <= int(d_id) < self.num_drones:
                    self.last_low_confidence[int(d_id)] = True

        self._refresh_watchdog_for_unmatched(range(self.num_drones))
        return self.get_states()

    def update(
        self,
        matches: Sequence[tuple[int, int]],
        measurements: np.ndarray | Sequence[Sequence[float]],
        nis_by_drone: Mapping[int, float] | None = None,
        low_confidence_ids: set[int] | Sequence[int] | None = None,
    ) -> dict[int, DroneState]:
        """Perform batched Joseph-form EKF measurement update and advance watchdog timers.

        Args:
            matches: Sequence of (drone_id, detection_index) pairs.
            measurements: Validated (M, 3) array of 3D arena detections.
            nis_by_drone: Optional precomputed D^2 values keyed by drone_id.
            low_confidence_ids: Optional set of drone_ids with close-proximity/ambiguity flags.
        """
        meas = np.asarray(measurements, dtype=np.float64)
        if meas.size == 0:
            meas = np.empty((0, 3), dtype=np.float64)
        elif meas.ndim == 1:
            meas = meas.reshape(1, 3)

        self.last_low_confidence.fill(False)
        if low_confidence_ids is not None:
            for d_id in low_confidence_ids:
                if 0 <= int(d_id) < self.num_drones:
                    self.last_low_confidence[int(d_id)] = True

        # Filter out any pairs referencing a sticky LOST drone
        valid_matches: list[tuple[int, int]] = []
        for d_id, m_idx in matches:
            d_i = int(d_id)
            m_j = int(m_idx)
            if 0 <= d_i < self.num_drones and self.status[d_i] != TrackStatus.LOST.value:
                valid_matches.append((d_i, m_j))

        matched_drone_ids = [pair[0] for pair in valid_matches]
        matched_meas_ids = [pair[1] for pair in valid_matches]

        if len(valid_matches) > 0:
            d_idx = np.asarray(matched_drone_ids, dtype=np.int64)
            m_idx = np.asarray(matched_meas_ids, dtype=np.int64)

            z_pred_all, S_all = self.get_innovation_matrices()
            z_pred_k = z_pred_all[d_idx]          # (K, 3)
            z_meas_k = meas[m_idx]                # (K, 3)
            y_k = z_meas_k - z_pred_k             # (K, 3) innovation residuals
            S_k = S_all[d_idx]                    # (K, 3, 3)
            P_k = self.P[d_idx]                   # (K, 6, 6)

            if self._measurement_jacobian_fn is not None:
                H_all = np.asarray(self._measurement_jacobian_fn(self.X), dtype=np.float64)
                H_k = H_all[d_idx]                # (K, 3, 6)
            else:
                H_k = np.broadcast_to(self.H[None, :, :], (len(d_idx), 3, 6))

            # Batched Kalman gain without matrix inversion:
            # K = P H^T S^{-1}  <=>  S K^T = H P^T
            HP_T = H_k @ np.swapaxes(P_k, -1, -2)                 # (K, 3, 6)
            K_T = np.linalg.solve(S_k, HP_T)                      # (K, 3, 6)
            K_gain = np.swapaxes(K_T, -1, -2)                     # (K, 6, 3)

            # Batched NIS computation: D^2 = y^T S^{-1} y
            S_inv_y = np.linalg.solve(S_k, y_k[:, :, None])[:, :, 0]  # (K, 3)
            computed_nis = np.maximum(np.einsum("ki,ki->k", y_k, S_inv_y), 0.0)

            # Batched state update: X^+ = X^- + K y
            self.X[d_idx] = self.X[d_idx] + np.einsum("kij,kj->ki", K_gain, y_k)

            # Batched Joseph-form covariance update:
            # P^+ = (I - K H) P^- (I - K H)^T + K R K^T
            I6 = np.eye(6, dtype=np.float64)[None, :, :]
            I_KH = I6 - (K_gain @ H_k)                            # (K, 6, 6)
            KRK_T = K_gain @ self.R_meas[None, :, :] @ np.swapaxes(K_gain, -1, -2)
            P_upd = (I_KH @ P_k @ np.swapaxes(I_KH, -1, -2)) + KRK_T
            P_upd = 0.5 * (P_upd + np.swapaxes(P_upd, -1, -2))
            P_upd += (1e-9 * np.eye(6, dtype=np.float64))[None, :, :]
            self.P[d_idx] = P_upd

            # Reset watchdog counters for matched drones
            self.time_since_update[d_idx] = 0.0
            self.missed_frames[d_idx] = 0
            self.last_matched[d_idx] = True
            for k_pos, drone_i in enumerate(d_idx):
                d_int = int(drone_i)
                self.status[d_int] = TrackStatus.OK.value
                if nis_by_drone is not None and d_int in nis_by_drone:
                    self.last_nis[d_int] = float(nis_by_drone[d_int])
                else:
                    self.last_nis[d_int] = float(computed_nis[k_pos])

        matched_set = set(matched_drone_ids)
        unmatched_ids = [i for i in range(self.num_drones) if i not in matched_set]
        if unmatched_ids:
            self._refresh_watchdog_for_unmatched(unmatched_ids)

        return self.get_states()

    def get_states(self) -> dict[int, DroneState]:
        """Return a dictionary {drone_id: DroneState} for all N drones."""
        result: dict[int, DroneState] = {}
        for i in range(self.num_drones):
            pos = self.X[i, :3].copy()
            vel = self.X[i, 3:6].copy()
            result[i] = DroneState(
                drone_id=i,
                position=pos,
                velocity=vel,
                status=self.status[i],
                matched=bool(self.last_matched[i]),
                time_since_update=float(self.time_since_update[i]),
                nis=float(self.last_nis[i]),
                low_confidence=bool(self.last_low_confidence[i]),
            )
        return result


# Convenient alias
MultiDroneEKF = VectorizedDroneTracker