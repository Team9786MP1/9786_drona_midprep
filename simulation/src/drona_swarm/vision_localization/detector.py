"""Detector interface, camera-to-arena point converter, and synthetic SimDetector."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Sequence

import numpy as np

from vision_localization.calibration import CameraCalibrator
from vision_localization.config import (
    ArenaBoundsConfig,
    LocalizationConfig,
    SimulationConfig,
    load_config,
)


@dataclass(frozen=True)
class FrameDetections:
    """Unlabelled 3D marker detections in the common Arena Frame for a single camera frame."""

    points_arena: np.ndarray  # Shape (M, 3), dtype float64, coordinates [x, y, z] in meters
    capture_ts: float         # Frame capture timestamp in seconds
    now_ts: float             # System receive timestamp in seconds


class Detector(ABC):
    """Abstract base interface for simulation and hardware marker detectors."""

    @abstractmethod
    def detect(self, *args, **kwargs) -> FrameDetections:
        """Produce a FrameDetections packet for a single frame."""

    def reset(self, seed: int | None = None) -> None:
        """Reset internal detector state or random number generator if applicable."""


class ArenaPointConverter:
    """Converts raw 3D camera-frame marker positions into the right-handed Arena Frame."""

    def __init__(self, calibrator: CameraCalibrator) -> None:
        self.calibrator = calibrator

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> ArenaPointConverter:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(calibrator=CameraCalibrator.from_config(cfg))

    def to_arena(
        self,
        points_cam: np.ndarray | Sequence[Sequence[float]],
        apply_undistort: bool = False,
        drone_rpy: np.ndarray | Sequence[Sequence[float]] | None = None,
        marker_offset_z: float = 0.0,
    ) -> np.ndarray:
        """Convert (M, 3) camera-frame coordinates [x_c, y_c, z_c] to Arena Frame [x, y, z].

        Optionally applies lens undistortion and compensates for top-mounted marker tilt
        parallax when drone roll/pitch/yaw angles (M, 3) in radians are supplied.
        """
        arr = np.asarray(points_cam, dtype=np.float64)
        if arr.size == 0:
            return np.empty((0, 3), dtype=np.float64)
        if arr.ndim == 1:
            if arr.shape[0] != 3:
                raise ValueError(f"points_cam 1D array must have length 3, got {arr.shape}.")
            arr = arr.reshape(1, 3)
        elif arr.ndim != 2 or arr.shape[1] != 3:
            raise ValueError(f"points_cam must have shape (M, 3), got {arr.shape}.")

        pts_arena = self.calibrator.cam_to_arena(arr, apply_undistort=apply_undistort)

        if drone_rpy is not None and marker_offset_z != 0.0 and pts_arena.shape[0] > 0:
            rpy = np.asarray(drone_rpy, dtype=np.float64).reshape(-1, 3)
            if rpy.shape[0] != pts_arena.shape[0]:
                raise ValueError(
                    f"drone_rpy length ({rpy.shape[0]}) must match points_cam length ({pts_arena.shape[0]})."
                )
            roll = rpy[:, 0]
            pitch = rpy[:, 1]
            pts_arena = pts_arena.copy()
            pts_arena[:, 0] -= marker_offset_z * np.sin(pitch)
            pts_arena[:, 1] += marker_offset_z * np.sin(roll) * np.cos(pitch)
            pts_arena[:, 2] -= marker_offset_z * np.cos(roll) * np.cos(pitch)

        return np.ascontiguousarray(pts_arena, dtype=np.float64)

    def frame_from_cam_points(
        self,
        points_cam: np.ndarray | Sequence[Sequence[float]],
        capture_ts: float,
        now_ts: float | None = None,
        apply_undistort: bool = False,
    ) -> FrameDetections:
        """Convert raw camera-frame points and wrap them in a FrameDetections packet."""
        cap_t = float(capture_ts)
        recv_t = float(now_ts) if now_ts is not None else cap_t
        pts_arena = self.to_arena(points_cam, apply_undistort=apply_undistort)
        return FrameDetections(points_arena=pts_arena, capture_ts=cap_t, now_ts=recv_t)


class SimDetector(Detector):
    """Synthetic marker detector with configurable noise, dropouts, glitches, clutter, and shuffling."""

    def __init__(
        self,
        sim_cfg: SimulationConfig,
        arena_bounds: ArenaBoundsConfig,
        converter: ArenaPointConverter | None = None,
    ) -> None:
        self.sim_cfg = sim_cfg
        self.arena_bounds = arena_bounds
        self.converter = converter
        self._rng = np.random.default_rng(self.sim_cfg.seed)

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> SimDetector:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(
            sim_cfg=cfg.simulation,
            arena_bounds=cfg.arena_bounds,
            converter=ArenaPointConverter.from_config(cfg),
        )

    def reset(self, seed: int | None = None) -> None:
        """Reset the internal random number generator for reproducible simulation runs."""
        effective_seed = self.sim_cfg.seed if seed is None else int(seed)
        self._rng = np.random.default_rng(effective_seed)

    def detect(
        self,
        gt_positions_arena: np.ndarray | Sequence[Sequence[float]],
        capture_ts: float,
        now_ts: float | None = None,
        latency_s: float = 0.0,
        shuffle: bool = True,
        enable_faults: bool = True,
    ) -> FrameDetections:
        """Generate synthetic unlabelled (M, 3) arena detections from true 3D drone positions.

        Steps performed when enable_faults=True:
        1. Per-drone random marker dropout with probability sim_cfg.dropout_prob.
        2. Anisotropic 3D Gaussian measurement noise (pos_noise_std_xy, pos_noise_std_z).
        3. Per-detection large outlier glitch with probability sim_cfg.outlier_prob.
        4. Poisson-distributed false positive detections inside arena_bounds.
        5. Camera-frame round-trip conversion (arena_to_cam -> ArenaPointConverter.to_arena).
        6. Random row permutation (when shuffle=True) so output order is completely anonymous.
        """
        gt = np.asarray(gt_positions_arena, dtype=np.float64)
        if gt.size == 0:
            gt = np.empty((0, 3), dtype=np.float64)
        elif gt.ndim == 1:
            if gt.shape[0] != 3:
                raise ValueError(f"gt_positions_arena 1D array must have length 3, got {gt.shape}.")
            gt = gt.reshape(1, 3)
        elif gt.ndim != 2 or gt.shape[1] != 3:
            raise ValueError(f"gt_positions_arena must have shape (N, 3), got {gt.shape}.")

        if not np.all(np.isfinite(gt)):
            raise ValueError("gt_positions_arena contains non-finite values (NaN or Inf).")

        cap_t = float(capture_ts)
        recv_t = float(now_ts) if now_ts is not None else (cap_t + float(latency_s))

        pts = gt.copy()

        if enable_faults:
            # 1. Per-drone random marker dropouts
            if pts.shape[0] > 0 and self.sim_cfg.dropout_prob > 0.0:
                keep_mask = self._rng.random(pts.shape[0]) >= self.sim_cfg.dropout_prob
                pts = pts[keep_mask]

            # 2. Anisotropic 3D Gaussian sensor noise (XY vs Z optical depth)
            if pts.shape[0] > 0:
                noise_std = np.array(
                    [
                        self.sim_cfg.pos_noise_std_xy,
                        self.sim_cfg.pos_noise_std_xy,
                        self.sim_cfg.pos_noise_std_z,
                    ],
                    dtype=np.float64,
                )
                if np.any(noise_std > 0.0):
                    pts = pts + self._rng.normal(loc=0.0, scale=noise_std, size=pts.shape)

            # 3. Occasional large measurement glitches / reflections
            if pts.shape[0] > 0 and self.sim_cfg.outlier_prob > 0.0 and self.sim_cfg.outlier_scale_m > 0.0:
                outlier_mask = self._rng.random(pts.shape[0]) < self.sim_cfg.outlier_prob
                n_outliers = int(np.sum(outlier_mask))
                if n_outliers > 0:
                    glitches = self._rng.uniform(
                        low=-self.sim_cfg.outlier_scale_m,
                        high=self.sim_cfg.outlier_scale_m,
                        size=(n_outliers, 3),
                    )
                    pts[outlier_mask] += glitches

            # 4. False positive clutter detections drawn from Poisson(false_positive_rate)
            if self.sim_cfg.false_positive_rate > 0.0:
                n_fp = int(self._rng.poisson(self.sim_cfg.false_positive_rate))
                if n_fp > 0:
                    fp_x = self._rng.uniform(self.arena_bounds.x_min, self.arena_bounds.x_max, size=n_fp)
                    fp_y = self._rng.uniform(self.arena_bounds.y_min, self.arena_bounds.y_max, size=n_fp)
                    fp_z = self._rng.uniform(
                        max(0.0, self.arena_bounds.z_min),
                        self.arena_bounds.z_max,
                        size=n_fp,
                    )
                    fp_pts = np.column_stack((fp_x, fp_y, fp_z))
                    pts = np.vstack((pts, fp_pts)) if pts.shape[0] > 0 else fp_pts

        # 5. Exercise the camera-to-arena coordinate converter if configured
        if self.converter is not None and pts.shape[0] > 0:
            pts_cam = self.converter.calibrator.arena_to_cam(pts)
            pts = self.converter.to_arena(pts_cam, apply_undistort=False)

        # 6. Shuffle row order so detections are completely anonymous and unordered
        if shuffle and pts.shape[0] > 1:
            perm = self._rng.permutation(pts.shape[0])
            pts = pts[perm]

        return FrameDetections(
            points_arena=np.ascontiguousarray(pts, dtype=np.float64),
            capture_ts=cap_t,
            now_ts=recv_t,
        )


class ExternalDetectorAdapter(Detector):
    """Adapter interface for plugging in the real overhead marker detector in hardware or simulation.

    Accepts either:
    - Raw camera-frame 3D coordinates passed directly to `detect(raw_camera_points, capture_ts, now_ts)`, or
    - A custom `frame_provider` callable returning `(raw_camera_points, capture_ts)`.
    """

    def __init__(
        self,
        converter: ArenaPointConverter,
        apply_undistort: bool = False,
        frame_provider: Callable[[], tuple[Sequence[Sequence[float]] | np.ndarray, float]] | None = None,
    ) -> None:
        self.converter = converter
        self.apply_undistort = apply_undistort
        self.frame_provider = frame_provider

    @classmethod
    def from_config(
        cls,
        cfg: LocalizationConfig | str | Path | None = None,
        apply_undistort: bool = False,
        frame_provider: Callable[[], tuple[Sequence[Sequence[float]] | np.ndarray, float]] | None = None,
    ) -> ExternalDetectorAdapter:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(
            converter=ArenaPointConverter.from_config(cfg),
            apply_undistort=apply_undistort,
            frame_provider=frame_provider,
        )

    def detect(
        self,
        raw_camera_points: np.ndarray | Sequence[Sequence[float]] | None = None,
        capture_ts: float | None = None,
        now_ts: float | None = None,
    ) -> FrameDetections:
        """Convert external camera-frame 3D detections into an Arena-Frame FrameDetections packet."""
        if raw_camera_points is None:
            if self.frame_provider is None:
                raise ValueError(
                    "ExternalDetectorAdapter.detect() requires either raw_camera_points or a configured frame_provider."
                )
            raw_camera_points, provider_ts = self.frame_provider()
            if capture_ts is None:
                capture_ts = provider_ts

        if capture_ts is None:
            raise ValueError("capture_ts must be provided when calling ExternalDetectorAdapter.detect().")

        return self.converter.frame_from_cam_points(
            points_cam=raw_camera_points,
            capture_ts=float(capture_ts),
            now_ts=float(now_ts) if now_ts is not None else float(capture_ts),
            apply_undistort=self.apply_undistort,
        )