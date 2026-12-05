"""Master orchestration pipeline tying calibration, detection, gates, tracker, and association together."""

from __future__ import annotations

from pathlib import Path
from dataclasses import replace
from typing import Mapping, Sequence

import numpy as np
from scipy.optimize import linear_sum_assignment

from vision_localization.association import TwoStageCascadeMatcher
from vision_localization.calibration import CameraCalibrator
from vision_localization.config import LocalizationConfig, load_config
from vision_localization.detector import ArenaPointConverter
from vision_localization.gates import ValidationGates
from vision_localization.tracker import DroneState, TrackStatus, VectorizedDroneTracker


class LocalizationPipeline:
    """Master pipeline orchestrator exposing the stable public API for ROS 2 and control teammates."""

    def __init__(self, cfg: LocalizationConfig) -> None:
        self.cfg = cfg
        self.calibrator = CameraCalibrator.from_config(cfg)
        self.converter = ArenaPointConverter(self.calibrator)
        self.gates = ValidationGates.from_config(cfg)
        self.tracker = VectorizedDroneTracker.from_config(cfg)
        self.matcher = TwoStageCascadeMatcher.from_config(cfg)
        self._ids_locked = False

    @classmethod
    def from_config(cls, path: str | Path | None = None) -> LocalizationPipeline:
        cfg = load_config(path)
        return cls(cfg)

    def lock_ids(
        self,
        initial_points_arena: np.ndarray | Sequence[Sequence[float]],
        capture_ts: float,
    ) -> dict[int, np.ndarray]:
        """Run pre-takeoff ID bootstrapping using 1-to-1 Hungarian assignment against start_positions.

        Raises:
            ValueError: If fewer than N valid points are visible or max assignment distance exceeds limit.
        """
        pts = np.asarray(initial_points_arena, dtype=np.float64)
        if pts.size == 0 or pts.ndim != 2 or pts.shape[0] < self.cfg.num_drones:
            raise ValueError(
                f"lock_ids requires at least {self.cfg.num_drones} initial detections, "
                f"got shape {pts.shape if pts.size > 0 else (0,)}."
            )

        valid_pts, _ = self.gates.filter_bounds(pts)
        if valid_pts.shape[0] < self.cfg.num_drones:
            raise ValueError(
                f"Only {valid_pts.shape[0]} detections passed arena bounds "
                f"(need at least num_drones={self.cfg.num_drones})."
            )

        # Build distance cost matrix between start_positions (N, 3) and detections (M, 3)
        starts = self.cfg.start_positions
        diff = starts[:, None, :] - valid_pts[None, :, :]
        cost_mat = np.linalg.norm(diff, axis=-1)

        row_ind, col_ind = linear_sum_assignment(cost_mat)
        id_map: dict[int, np.ndarray] = {}

        for r, c in zip(row_ind, col_ind):
            dist = float(cost_mat[r, c])
            if dist > self.cfg.gating.lock_max_distance_m:
                raise ValueError(
                    f"Initial detection assigned to drone_id {r} is too far from start position "
                    f"(distance {dist:.3f} m > lock_max_distance_m {self.cfg.gating.lock_max_distance_m} m)."
                )
            id_map[int(r)] = valid_pts[c].copy()

        # Initialize tracker state at locked positions
        init_pos_arr = np.array([id_map[i] for i in range(self.cfg.num_drones)], dtype=np.float64)
        self.tracker.reset(position=init_pos_arr, capture_ts=float(capture_ts))
        self._ids_locked = True
        return id_map

    def process_frame(
        self,
        points_arena: np.ndarray | Sequence[Sequence[float]],
        capture_ts: float,
        now_ts: float,
        control_accel: np.ndarray | None = None,
        marker_ids: Sequence[int] | None = None,
    ) -> dict[int, DroneState]:
        """Process a single camera frame through prediction, gating, association, update, and watchdog.

        Args:
            points_arena: (M, 3) unlabelled 3D arena coordinates (or camera points if using converter).
            capture_ts: Frame capture timestamp in seconds.
            now_ts: System receive timestamp in seconds.
            control_accel: Optional (N, 3) feedforward control acceleration input.
        """
        cap_t = float(capture_ts)
        now_t = float(now_ts)

        if not self._ids_locked:
            raise RuntimeError('Call lock_ids with fresh launch-pad detections before processing frames.')
        stale, _ = self.gates.check_staleness(cap_t, now_t)
        last = self.tracker.last_capture_ts
        if stale or (last is not None and cap_t <= last):
            return self.poll(now_t)

        # Health must be updated before association, including after silence.
        self.poll(cap_t)

        # 1. EKF Predict Step to capture time
        self.tracker.predict(cap_t, control_accel=control_accel)
        pred_pos, innov_covs = self.tracker.get_innovation_matrices()

        # 2. Three-Stage Gating
        gate_res = self.gates.evaluate(
            points_arena=points_arena,
            capture_ts=cap_t,
            now_ts=now_t,
            pred_positions=pred_pos,
            innovation_covs=innov_covs,
        )

        if gate_res.is_stale or gate_res.valid_points.shape[0] == 0:
            return self.tracker.mark_all_unmatched()

        # 3. Two-Stage Cascade Hungarian Association
        if marker_ids is not None:
            hints = np.asarray(marker_ids, dtype=int)
            pts = np.asarray(points_arena, dtype=float).reshape(-1, 3)
            if hints.shape != (len(pts),) or np.any((hints < 0) | (hints >= self.cfg.num_drones)):
                raise ValueError('marker_ids must identify each measurement with a configured drone ID')
            _, bounds_mask = self.gates.filter_bounds(pts)
            valid_hints = hints[bounds_mask]
            # Identity constrains association; it never bypasses geometric gates.
            gate_res.d2_matrix[np.arange(self.cfg.num_drones)[:,None] != valid_hints[None,:]] = np.inf
        assoc = self.matcher.associate(
            statuses=self.tracker.status,
            d2_matrix=gate_res.d2_matrix,
            pred_positions=pred_pos,
        )

        # Map local valid detection indices back to original valid points array
        mapped_matches = [(d_id, det_idx) for d_id, det_idx in assoc.matches]

        # 4. EKF Measurement Update and Watchdog
        states = self.tracker.update(
            matches=mapped_matches,
            measurements=gate_res.valid_points,
            nis_by_drone=assoc.nis_by_drone,
            low_confidence_ids=assoc.low_confidence_drones,
        )
        return states

    def poll(self, now_ts: float) -> dict[int, DroneState]:
        """Age health and predict output without advancing the capture-time filter.

        This allows delayed but fresh captures to be processed once, while
        timer callbacks still detect a camera that has stopped publishing.
        """
        now_t=float(now_ts)
        if not np.isfinite(now_t):
            raise ValueError('now_ts must be finite')
        last=self.tracker.last_capture_ts
        delta=max(0.,now_t-last) if last is not None else 0.
        result={}
        for i,state in self.tracker.get_states().items():
            age=state.time_since_update+delta
            status=state.status
            if status==TrackStatus.LOST.value or age>self.cfg.tracker.lost_timeout_s:
                status=TrackStatus.LOST.value
                self.tracker.X[i,3:]=0.
            elif age>self.cfg.tracker.ok_timeout_s:
                status=TrackStatus.DEGRADED.value
            self.tracker.status[i]=status
            lost=status==TrackStatus.LOST.value
            result[i]=replace(state,
                position=state.position.copy() if lost else state.position+state.velocity*delta,
                velocity=np.zeros(3) if lost else state.velocity.copy(),
                status=status,time_since_update=float(age),
                matched=state.matched and delta<1e-9)
        return result

    def reset(
        self,
        drone_id: int | None = None,
        position: np.ndarray | Sequence[float] | None = None,
        capture_ts: float | None = None,
    ) -> None:
        """Reset filter state for a single drone (clearing sticky LOST) or the entire swarm."""
        self.tracker.reset(drone_id=drone_id, position=position, capture_ts=capture_ts)
