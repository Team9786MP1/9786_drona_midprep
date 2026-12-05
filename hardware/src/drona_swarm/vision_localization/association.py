"""Two-stage cascade Hungarian data association for multi-drone tracking."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
from scipy.optimize import linear_sum_assignment

from vision_localization.config import GatingConfig, LocalizationConfig, load_config
from vision_localization.tracker import TrackStatus


@dataclass(frozen=True)
class AssociationResult:
    """Result of the two-stage cascade Hungarian assignment."""

    matches: list[tuple[int, int]]       # List of (drone_id, detection_index) pairs
    unmatched_drones: list[int]          # List of unmatched drone indices
    unmatched_detections: list[int]      # List of unassigned detection indices
    low_confidence_drones: set[int]      # Set of drone indices flagged with low association confidence
    nis_by_drone: dict[int, float]       # Precomputed squared Mahalanobis distance (D^2) keyed by drone_id


class TwoStageCascadeMatcher:
    """Two-stage cascade Hungarian matcher prioritizing OK tracks over DEGRADED coasting tracks."""

    def __init__(self, gating_cfg: GatingConfig) -> None:
        self.cfg = gating_cfg
        self.blocking_penalty = 1e6

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> TwoStageCascadeMatcher:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(gating_cfg=cfg.gating)

    def associate(
        self,
        statuses: Sequence[str],
        d2_matrix: np.ndarray,
        pred_positions: np.ndarray,
    ) -> AssociationResult:
        """Perform two-stage cascade Hungarian assignment between drone tracks and camera detections.

        Args:
            statuses: Sequence of length N containing track health status strings ("OK", "DEGRADED", "LOST").
            d2_matrix: Shape (N, M) squared Mahalanobis distance D^2(i, j) matrix.
            pred_positions: Shape (N, 3) predicted 3D positions used for close-proximity checks.

        Returns:
            AssociationResult containing valid matches, unmatched lists, low-confidence flags, and NIS values.
        """
        stat_arr = [str(s) for s in statuses]
        n_drones = len(stat_arr)
        d2 = np.asarray(d2_matrix, dtype=np.float64)

        if d2.ndim != 2 or d2.shape[0] != n_drones:
            raise ValueError(
                f"d2_matrix shape {d2.shape} must be compatible with n_drones={n_drones}."
            )
        n_dets = d2.shape[1]

        matches: list[tuple[int, int]] = []
        unmatched_drones: list[int] = []
        unmatched_dets: list[int] = []
        low_conf: set[int] = set()
        nis_map: dict[int, float] = {}

        matched_drone_set: set[int] = set()
        matched_det_set: set[int] = set()

        # Identify track categories
        ok_indices = [i for i, s in enumerate(stat_arr) if s == TrackStatus.OK.value]
        degraded_indices = [i for i, s in enumerate(stat_arr) if s == TrackStatus.DEGRADED.value]
        lost_indices = set(i for i, s in enumerate(stat_arr) if s == TrackStatus.LOST.value)

        # LOST trackers take part in neither stage
        for i in lost_indices:
            unmatched_drones.append(i)

        # ------------------------------------------------------------------
        # STAGE 1: Match OK tracks against all detections using Stage 1 gate
        # ------------------------------------------------------------------
        if len(ok_indices) > 0 and n_dets > 0:
            cost_matrix_1 = np.full((n_drones, n_dets), self.blocking_penalty, dtype=np.float64)
            for idx, i in enumerate(ok_indices):
                for j in range(n_dets):
                    if d2[i, j] <= self.cfg.stage1_chi2_threshold:
                        cost_matrix_1[i, j] = d2[i, j]

            row_ind, col_ind = linear_sum_assignment(cost_matrix_1)
            for r, c in zip(row_ind, col_ind):
                if r in ok_indices and cost_matrix_1[r, c] < self.blocking_penalty:
                    matches.append((int(r), int(c)))
                    matched_drone_set.add(int(r))
                    matched_det_set.add(int(c))
                    nis_map[int(r)] = float(d2[r, c])

        # Find remaining unmatched OK tracks and remaining detections
        remaining_ok = [i for i in ok_indices if i not in matched_drone_set]
        unmatched_drones.extend(remaining_ok)
        available_dets_1 = [j for j in range(n_dets) if j not in matched_det_set]

        # ------------------------------------------------------------------
        # STAGE 2: Match DEGRADED (and unmatched OK) tracks against remaining detections
        # ------------------------------------------------------------------
        stage2_drones = degraded_indices + remaining_ok
        if len(stage2_drones) > 0 and len(available_dets_1) > 0:
            cost_matrix_2 = np.full((n_drones, n_dets), self.blocking_penalty, dtype=np.float64)
            for i in stage2_drones:
                for j in available_dets_1:
                    if d2[i, j] <= self.cfg.stage2_chi2_threshold:
                        cost_matrix_2[i, j] = d2[i, j]

            row_ind, col_ind = linear_sum_assignment(cost_matrix_2)
            for r, c in zip(row_ind, col_ind):
                if r in stage2_drones and cost_matrix_2[r, c] < self.blocking_penalty and c not in matched_det_set:
                    matches.append((int(r), int(c)))
                    matched_drone_set.add(int(r))
                    matched_det_set.add(int(c))
                    nis_map[int(r)] = float(d2[r, c])

        # Finalize unmatched tracking lists
        for i in degraded_indices:
            if i not in matched_drone_set:
                unmatched_drones.append(i)

        unmatched_dets = [j for j in range(n_dets) if j not in matched_det_set]

        # ------------------------------------------------------------------
        # Low-Confidence & Proximity Ambiguity Checks
        # ------------------------------------------------------------------
        pred_pos = np.asarray(pred_positions, dtype=np.float64)
        if pred_pos.ndim == 2 and pred_pos.shape[0] > 1:
            # Check inter-drone close proximity (< 0.25 m)
            diff = pred_pos[:, None, :] - pred_pos[None, :, :]
            dist_mat = np.linalg.norm(diff, axis=-1)
            np.fill_diagonal(dist_mat, np.inf)
            close_pairs = np.any(dist_mat < 0.25, axis=1)
            for i in range(n_drones):
                if close_pairs[i]:
                    low_conf.add(i)

        # Check association ambiguity margin (if best vs 2nd-best D^2 is tight)
        if d2.shape[0] > 0 and d2.shape[1] > 1:
            for drone_id, det_idx in matches:
                row_costs = np.sort(d2[drone_id][np.isfinite(d2[drone_id])])
                if row_costs.size >= 2:
                    gap = row_costs[1] - row_costs[0]
                    if gap < self.cfg.ambiguity_margin_d2:
                        low_conf.add(drone_id)

        return AssociationResult(
            matches=matches,
            unmatched_drones=[i for i in range(n_drones) if i not in matched_drone_set],
            unmatched_detections=unmatched_dets,
            low_confidence_drones=low_conf,
            nis_by_drone=nis_map,
        )
