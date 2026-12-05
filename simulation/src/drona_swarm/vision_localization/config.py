"""Configuration loader and strict validator for vision_localization."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

DEFAULT_CONFIG_PATH = Path(__file__).resolve().with_name("config.yaml")


@dataclass(frozen=True)
class ArenaBoundsConfig:
    """3D axis-aligned arena bounding box in meters."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ArenaBoundsConfig:
        required = ("x_min", "x_max", "y_min", "y_max", "z_min", "z_max")
        for key in required:
            if key not in data:
                raise ValueError(f"Missing required arena_bounds key: '{key}'")

        bounds = cls(
            x_min=float(data["x_min"]),
            x_max=float(data["x_max"]),
            y_min=float(data["y_min"]),
            y_max=float(data["y_max"]),
            z_min=float(data["z_min"]),
            z_max=float(data["z_max"]),
        )
        bounds.validate()
        return bounds

    def validate(self) -> None:
        vals = (self.x_min, self.x_max, self.y_min, self.y_max, self.z_min, self.z_max)
        if not all(np.isfinite(vals)):
            raise ValueError("All arena_bounds values must be finite numbers.")
        if self.x_min >= self.x_max:
            raise ValueError(f"arena_bounds.x_min ({self.x_min}) must be < x_max ({self.x_max}).")
        if self.y_min >= self.y_max:
            raise ValueError(f"arena_bounds.y_min ({self.y_min}) must be < y_max ({self.y_max}).")
        if self.z_min >= self.z_max:
            raise ValueError(f"arena_bounds.z_min ({self.z_min}) must be < z_max ({self.z_max}).")

    def contains(self, point: np.ndarray) -> bool:
        """Return True if a 3D point [x, y, z] lies within (or on) the arena bounds."""
        x, y, z = float(point[0]), float(point[1]), float(point[2])
        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
            and self.z_min <= z <= self.z_max
        )


@dataclass(frozen=True)
class CameraConfig:
    """Overhead camera intrinsic and extrinsic calibration parameters."""

    fps: float
    resolution: tuple[int, int]
    K: np.ndarray
    dist_coeffs: np.ndarray
    R: np.ndarray
    T: np.ndarray

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CameraConfig:
        required = ("fps", "resolution", "K", "dist_coeffs", "R", "T")
        for key in required:
            if key not in data:
                raise ValueError(f"Missing required camera key: '{key}'")

        res_raw = data["resolution"]
        if not isinstance(res_raw, (list, tuple)) or len(res_raw) != 2:
            raise ValueError("camera.resolution must be a 2-element [width, height] list.")
        resolution = (int(res_raw[0]), int(res_raw[1]))

        K = np.asarray(data["K"], dtype=np.float64)
        dist_coeffs = np.asarray(data["dist_coeffs"], dtype=np.float64).reshape(-1)
        R = np.asarray(data["R"], dtype=np.float64)
        T = np.asarray(data["T"], dtype=np.float64).reshape(-1)

        # Freeze numpy arrays so config remains immutable at runtime
        K.setflags(write=False)
        dist_coeffs.setflags(write=False)
        R.setflags(write=False)
        T.setflags(write=False)

        cam = cls(
            fps=float(data["fps"]),
            resolution=resolution,
            K=K,
            dist_coeffs=dist_coeffs,
            R=R,
            T=T,
        )
        cam.validate()
        return cam

    def validate(self) -> None:
        if not np.isfinite(self.fps) or self.fps <= 0.0:
            raise ValueError(f"camera.fps must be > 0, got {self.fps}.")
        if self.resolution[0] <= 0 or self.resolution[1] <= 0:
            raise ValueError(f"camera.resolution must have positive dimensions, got {self.resolution}.")

        if self.K.shape != (3, 3) or not np.all(np.isfinite(self.K)):
            raise ValueError(f"camera.K must be a finite (3, 3) matrix, got shape {self.K.shape}.")
        if self.K[0, 0] <= 0.0 or self.K[1, 1] <= 0.0:
            raise ValueError("camera.K focal lengths K[0, 0] and K[1, 1] must be strictly positive.")
        if not np.isclose(self.K[2, 2], 1.0, atol=1e-6):
            raise ValueError(f"camera.K[2, 2] must be 1.0, got {self.K[2, 2]}.")

        if self.dist_coeffs.size not in (4, 5, 8, 12, 14) or not np.all(np.isfinite(self.dist_coeffs)):
            raise ValueError(
                f"camera.dist_coeffs must be a finite 1D array of length 4, 5, 8, 12, or 14; "
                f"got shape {self.dist_coeffs.shape}."
            )

        if self.R.shape != (3, 3) or not np.all(np.isfinite(self.R)):
            raise ValueError(f"camera.R must be a finite (3, 3) matrix, got shape {self.R.shape}.")
        orth_err = np.linalg.norm(self.R.T @ self.R - np.eye(3), ord="fro")
        det_r = float(np.linalg.det(self.R))
        if orth_err > 1e-3 or not np.isclose(det_r, 1.0, atol=1e-3):
            raise ValueError(
                f"camera.R must be a valid right-handed 3D rotation matrix in SO(3) "
                f"(||R^T R - I||_F={orth_err:.6f}, det(R)={det_r:.6f})."
            )

        if self.T.shape != (3,) or not np.all(np.isfinite(self.T)):
            raise ValueError(f"camera.T must be a finite (3,) vector, got shape {self.T.shape}.")


@dataclass(frozen=True)
class GatingConfig:
    """Thresholds for 3-stage validation gating and cascade association."""

    max_frame_staleness_s: float
    mahalanobis_df: int
    stage1_chi2_threshold: float
    stage2_chi2_threshold: float
    ambiguity_margin_d2: float
    lock_max_distance_m: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> GatingConfig:
        required = (
            "max_frame_staleness_s",
            "mahalanobis_df",
            "stage1_chi2_threshold",
            "stage2_chi2_threshold",
            "ambiguity_margin_d2",
            "lock_max_distance_m",
        )
        for key in required:
            if key not in data:
                raise ValueError(f"Missing required gating key: '{key}'")

        gating = cls(
            max_frame_staleness_s=float(data["max_frame_staleness_s"]),
            mahalanobis_df=int(data["mahalanobis_df"]),
            stage1_chi2_threshold=float(data["stage1_chi2_threshold"]),
            stage2_chi2_threshold=float(data["stage2_chi2_threshold"]),
            ambiguity_margin_d2=float(data["ambiguity_margin_d2"]),
            lock_max_distance_m=float(data["lock_max_distance_m"]),
        )
        gating.validate()
        return gating

    def validate(self) -> None:
        if not np.isfinite(self.max_frame_staleness_s) or self.max_frame_staleness_s <= 0.0:
            raise ValueError("gating.max_frame_staleness_s must be > 0.")
        if self.mahalanobis_df != 3:
            raise ValueError(f"gating.mahalanobis_df must be 3 for 3D position gating, got {self.mahalanobis_df}.")
        if not np.isfinite(self.stage1_chi2_threshold) or self.stage1_chi2_threshold <= 0.0:
            raise ValueError("gating.stage1_chi2_threshold must be > 0.")
        if not np.isfinite(self.stage2_chi2_threshold) or self.stage2_chi2_threshold < self.stage1_chi2_threshold:
            raise ValueError(
                f"gating.stage2_chi2_threshold ({self.stage2_chi2_threshold}) must be >= "
                f"stage1_chi2_threshold ({self.stage1_chi2_threshold})."
            )
        if not np.isfinite(self.ambiguity_margin_d2) or self.ambiguity_margin_d2 < 0.0:
            raise ValueError("gating.ambiguity_margin_d2 must be >= 0.")
        if not np.isfinite(self.lock_max_distance_m) or self.lock_max_distance_m <= 0.0:
            raise ValueError("gating.lock_max_distance_m must be > 0.")


@dataclass(frozen=True)
class TrackerConfig:
    """Parameters for the batched 6-DOF constant-velocity Kalman filter and watchdog."""

    sigma_accel_xy: float
    sigma_accel_z: float
    sigma_meas_xy: float
    sigma_meas_z: float
    init_pos_std: float
    init_vel_std: float
    min_dt_s: float
    max_dt_s: float
    ok_timeout_s: float
    lost_timeout_s: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TrackerConfig:
        required = (
            "sigma_accel_xy",
            "sigma_accel_z",
            "sigma_meas_xy",
            "sigma_meas_z",
            "init_pos_std",
            "init_vel_std",
            "min_dt_s",
            "max_dt_s",
            "ok_timeout_s",
            "lost_timeout_s",
        )
        for key in required:
            if key not in data:
                raise ValueError(f"Missing required tracker key: '{key}'")

        tracker = cls(
            sigma_accel_xy=float(data["sigma_accel_xy"]),
            sigma_accel_z=float(data["sigma_accel_z"]),
            sigma_meas_xy=float(data["sigma_meas_xy"]),
            sigma_meas_z=float(data["sigma_meas_z"]),
            init_pos_std=float(data["init_pos_std"]),
            init_vel_std=float(data["init_vel_std"]),
            min_dt_s=float(data["min_dt_s"]),
            max_dt_s=float(data["max_dt_s"]),
            ok_timeout_s=float(data["ok_timeout_s"]),
            lost_timeout_s=float(data["lost_timeout_s"]),
        )
        tracker.validate()
        return tracker

    def validate(self) -> None:
        positive_fields = {
            "sigma_accel_xy": self.sigma_accel_xy,
            "sigma_accel_z": self.sigma_accel_z,
            "sigma_meas_xy": self.sigma_meas_xy,
            "sigma_meas_z": self.sigma_meas_z,
            "init_pos_std": self.init_pos_std,
            "init_vel_std": self.init_vel_std,
            "min_dt_s": self.min_dt_s,
            "max_dt_s": self.max_dt_s,
            "ok_timeout_s": self.ok_timeout_s,
            "lost_timeout_s": self.lost_timeout_s,
        }
        for name, val in positive_fields.items():
            if not np.isfinite(val) or val <= 0.0:
                raise ValueError(f"tracker.{name} must be finite and > 0, got {val}.")

        if self.min_dt_s >= self.max_dt_s:
            raise ValueError(
                f"tracker.min_dt_s ({self.min_dt_s}) must be < tracker.max_dt_s ({self.max_dt_s})."
            )
        if self.ok_timeout_s >= self.lost_timeout_s:
            raise ValueError(
                f"tracker.ok_timeout_s ({self.ok_timeout_s}) must be < "
                f"tracker.lost_timeout_s ({self.lost_timeout_s})."
            )


@dataclass(frozen=True)
class SimulationConfig:
    """Parameters for synthetic SimDetector noise and fault injection."""

    seed: int
    pos_noise_std_xy: float
    pos_noise_std_z: float
    dropout_prob: float
    false_positive_rate: float
    outlier_prob: float
    outlier_scale_m: float

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SimulationConfig:
        required = (
            "seed",
            "pos_noise_std_xy",
            "pos_noise_std_z",
            "dropout_prob",
            "false_positive_rate",
            "outlier_prob",
            "outlier_scale_m",
        )
        for key in required:
            if key not in data:
                raise ValueError(f"Missing required simulation key: '{key}'")

        sim = cls(
            seed=int(data["seed"]),
            pos_noise_std_xy=float(data["pos_noise_std_xy"]),
            pos_noise_std_z=float(data["pos_noise_std_z"]),
            dropout_prob=float(data["dropout_prob"]),
            false_positive_rate=float(data["false_positive_rate"]),
            outlier_prob=float(data["outlier_prob"]),
            outlier_scale_m=float(data["outlier_scale_m"]),
        )
        sim.validate()
        return sim

    def validate(self) -> None:
        if not np.isfinite(self.pos_noise_std_xy) or self.pos_noise_std_xy < 0.0:
            raise ValueError("simulation.pos_noise_std_xy must be >= 0.")
        if not np.isfinite(self.pos_noise_std_z) or self.pos_noise_std_z < 0.0:
            raise ValueError("simulation.pos_noise_std_z must be >= 0.")
        if not (0.0 <= self.dropout_prob <= 1.0):
            raise ValueError(f"simulation.dropout_prob must be in [0, 1], got {self.dropout_prob}.")
        if not np.isfinite(self.false_positive_rate) or self.false_positive_rate < 0.0:
            raise ValueError("simulation.false_positive_rate must be >= 0.")
        if not (0.0 <= self.outlier_prob <= 1.0):
            raise ValueError(f"simulation.outlier_prob must be in [0, 1], got {self.outlier_prob}.")
        if not np.isfinite(self.outlier_scale_m) or self.outlier_scale_m < 0.0:
            raise ValueError("simulation.outlier_scale_m must be >= 0.")


@dataclass(frozen=True)
class WhyConConfig:
    """WhyCon ring-marker geometry and detector thresholds (RGB-only cameras such as the Lenovo FHD WC).

    The whole section is optional in config.yaml: every field has a default, so configuration
    files written before WhyCon support was added keep loading unchanged.
    """

    outer_diameter_m: float = 0.122      # Outer diameter of the black ring (m)
    inner_diameter_m: float = 0.050      # Diameter of the white inner disc (m)
    marker_offset_z_m: float = 0.0       # Height of the marker plane above the drone body origin (m)
    min_outer_px: float = 14.0           # Smallest accepted outer diameter in the image (px)
    max_outer_px: float = 400.0          # Largest accepted outer diameter in the image (px)
    threshold_block_px: int = 101        # Adaptive-threshold window (px, odd); must exceed the marker size in px
    threshold_offset: float = 12.0       # Grey levels below the local mean that count as "black"
    min_contrast: float = 40.0           # Minimum white - black grey-level difference of a marker
    min_axis_ratio: float = 0.35         # Minimum minor/major axis ratio (rejects edge-on shapes)
    max_shape_error: float = 0.08        # Allowed relative deviation of the outline from an ellipse
    area_ratio_tolerance: float = 0.40   # Allowed relative error of inner/outer area ratio
    blur_px: int = 3                     # Gaussian blur kernel before thresholding (odd, 0 or 1 disables)

    @classmethod
    def from_dict(cls, data: dict[str, Any] | None) -> WhyConConfig:
        data = dict(data or {})
        unknown = set(data) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"Unknown whycon key(s): {sorted(unknown)}")
        defaults = cls()
        values = {}
        for name in cls.__dataclass_fields__:
            default = getattr(defaults, name)
            raw = data.get(name, default)
            values[name] = int(raw) if isinstance(default, int) else float(raw)
        cfg = cls(**values)
        cfg.validate()
        return cfg

    def validate(self) -> None:
        for name in self.__dataclass_fields__:
            if not np.isfinite(float(getattr(self, name))):
                raise ValueError(f"whycon.{name} must be finite.")
        if not 0.0 < self.inner_diameter_m < self.outer_diameter_m:
            raise ValueError("whycon requires 0 < inner_diameter_m < outer_diameter_m.")
        if not 4.0 <= self.min_outer_px < self.max_outer_px:
            raise ValueError("whycon requires 4 <= min_outer_px < max_outer_px.")
        if self.threshold_block_px < 3 or self.threshold_block_px % 2 == 0:
            raise ValueError("whycon.threshold_block_px must be an odd integer >= 3.")
        if self.min_contrast <= 0.0:
            raise ValueError("whycon.min_contrast must be > 0.")
        if not 0.0 < self.min_axis_ratio <= 1.0:
            raise ValueError("whycon.min_axis_ratio must be in (0, 1].")
        if self.max_shape_error <= 0.0 or self.area_ratio_tolerance <= 0.0:
            raise ValueError("whycon.max_shape_error and area_ratio_tolerance must be > 0.")
        if self.blur_px < 0 or (self.blur_px > 1 and self.blur_px % 2 == 0):
            raise ValueError("whycon.blur_px must be 0, 1 or an odd integer.")


@dataclass(frozen=True)
class CaptureConfig:
    """USB camera capture settings (defaults suit a USB webcam such as the Lenovo FHD WC). Optional section."""

    source: str = "0"                # OpenCV device index ("0"), device path or video file
    width: int = 1280                # Must match camera.resolution and the calibration of camera.K
    height: int = 720
    fps: float = 30.0                # The Lenovo FHD WC delivers at most 30 fps at 720p
    fourcc: str = "MJPG"             # MJPG is required for 30 fps at 720p/1080p over USB 2.0
    autofocus: bool = False          # Autofocus changes the intrinsics while flying: keep it off
    focus: int = 0                   # Fixed focus value when autofocus is off (0 = far on most webcams)
    auto_exposure: bool = True       # False uses the fixed `exposure` value below
    exposure: float = -6.0           # Driver-specific manual exposure value
    latency_s: float = 0.08          # Exposure-to-arrival delay subtracted from the arrival time
    backend: str = "auto"            # "auto", "v4l2" (Linux), "dshow" or "msmf" (Windows)

    @classmethod
    def from_dict(cls, data: dict[str, Any] | None) -> CaptureConfig:
        data = dict(data or {})
        unknown = set(data) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f"Unknown capture key(s): {sorted(unknown)}")
        defaults = cls()
        values = {}
        for name in cls.__dataclass_fields__:
            default = getattr(defaults, name)
            raw = data.get(name, default)
            if isinstance(default, bool):
                if not isinstance(raw, bool):
                    raise ValueError(f"capture.{name} must be true or false.")
                values[name] = raw
            elif isinstance(default, int):
                values[name] = int(raw)
            elif isinstance(default, float):
                values[name] = float(raw)
            else:
                values[name] = str(raw).strip()
        cfg = cls(**values)
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if not self.source:
            raise ValueError("capture.source must not be empty.")
        if self.width <= 0 or self.height <= 0:
            raise ValueError("capture.width and capture.height must be > 0.")
        if not np.isfinite(self.fps) or self.fps <= 0.0:
            raise ValueError("capture.fps must be > 0.")
        if self.fourcc and len(self.fourcc) != 4:
            raise ValueError("capture.fourcc must be empty or exactly 4 characters, e.g. 'MJPG'.")
        if not np.isfinite(self.latency_s) or not 0.0 <= self.latency_s < 1.0:
            raise ValueError("capture.latency_s must be in [0, 1) seconds.")
        if self.backend.lower() not in ("auto", "v4l2", "dshow", "msmf"):
            raise ValueError("capture.backend must be 'auto', 'v4l2', 'dshow' or 'msmf'.")


@dataclass(frozen=True)
class LocalizationConfig:
    """Top-level validated configuration container for the localization pipeline."""

    mode: str
    num_drones: int
    start_positions: np.ndarray
    arena_bounds: ArenaBoundsConfig
    camera: CameraConfig
    gating: GatingConfig
    tracker: TrackerConfig
    simulation: SimulationConfig
    whycon: WhyConConfig = WhyConConfig()
    capture: CaptureConfig = CaptureConfig()

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> LocalizationConfig:
        if not isinstance(data, dict):
            raise ValueError("Top-level configuration must be a YAML mapping/dictionary.")

        required = (
            "mode",
            "num_drones",
            "start_positions",
            "arena_bounds",
            "camera",
            "gating",
            "tracker",
            "simulation",
        )
        for key in required:
            if key not in data:
                raise ValueError(f"Missing required top-level config key: '{key}'")

        mode = str(data["mode"]).strip().lower()
        num_drones = int(data["num_drones"])
        start_positions = np.asarray(data["start_positions"], dtype=np.float64)
        start_positions.setflags(write=False)

        cfg = cls(
            mode=mode,
            num_drones=num_drones,
            start_positions=start_positions,
            arena_bounds=ArenaBoundsConfig.from_dict(data["arena_bounds"]),
            camera=CameraConfig.from_dict(data["camera"]),
            gating=GatingConfig.from_dict(data["gating"]),
            tracker=TrackerConfig.from_dict(data["tracker"]),
            simulation=SimulationConfig.from_dict(data["simulation"]),
            whycon=WhyConConfig.from_dict(data.get("whycon")),
            capture=CaptureConfig.from_dict(data.get("capture")),
        )
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.mode not in ("sim", "hardware"):
            raise ValueError(f"mode must be 'sim' or 'hardware', got '{self.mode}'.")
        if self.num_drones < 1 or self.num_drones > 50:
            raise ValueError(f"num_drones must be between 1 and 50, got {self.num_drones}.")
        if self.start_positions.shape != (self.num_drones, 3):
            raise ValueError(
                f"start_positions must have shape ({self.num_drones}, 3), "
                f"got {self.start_positions.shape}."
            )
        if not np.all(np.isfinite(self.start_positions)):
            raise ValueError("start_positions must contain only finite coordinates.")

        for idx, pos in enumerate(self.start_positions):
            if not self.arena_bounds.contains(pos):
                raise ValueError(
                    f"start_positions[{idx}] = {pos.tolist()} lies outside arena_bounds "
                    f"[{self.arena_bounds.x_min}, {self.arena_bounds.x_max}] x "
                    f"[{self.arena_bounds.y_min}, {self.arena_bounds.y_max}] x "
                    f"[{self.arena_bounds.z_min}, {self.arena_bounds.z_max}]."
                )

        # Ensure distinct launch pads so pre-takeoff ID locking is unambiguous
        if self.num_drones > 1:
            diff = self.start_positions[:, None, :] - self.start_positions[None, :, :]
            dist_mat = np.linalg.norm(diff, axis=-1)
            np.fill_diagonal(dist_mat, np.inf)
            min_sep = float(np.min(dist_mat))
            if min_sep < 0.10:
                raise ValueError(
                    f"start_positions are too close together (min separation {min_sep:.3f} m < 0.10 m)."
                )


def load_config(path: str | Path | None = None) -> LocalizationConfig:
    """Load, parse, and validate a LocalizationConfig from a YAML file."""
    cfg_path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not cfg_path.is_file():
        raise FileNotFoundError(f"Configuration YAML file not found at: {cfg_path}")

    with cfg_path.open("r", encoding="utf-8") as f:
        raw_data = yaml.safe_load(f)

    if raw_data is None:
        raise ValueError(f"Configuration YAML file is empty: {cfg_path}")

    return LocalizationConfig.from_dict(raw_data)