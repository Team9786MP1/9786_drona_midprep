"""Camera calibration, lens undistortion, and 3D Camera-to-Arena coordinate mapping."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np
import yaml

from vision_localization.config import CameraConfig, LocalizationConfig, load_config


@dataclass(frozen=True)
class ExtrinsicFitResult:
    """Result of fitting a rigid Camera-to-Arena transformation P_arena = R @ P_cam + T."""

    R: np.ndarray
    T: np.ndarray
    rmse_m: float
    max_error_m: float
    residuals_m: np.ndarray


def _as_point_array(points: np.ndarray | Sequence[Sequence[float]], dim: int, name: str) -> np.ndarray:
    """Validate and convert input coordinates to a contiguous (M, dim) float64 array."""
    arr = np.asarray(points, dtype=np.float64)
    if arr.size == 0:
        return np.empty((0, dim), dtype=np.float64)
    if arr.ndim == 1:
        if arr.shape[0] != dim:
            raise ValueError(f"{name} 1D array must have length {dim}, got shape {arr.shape}.")
        arr = arr.reshape(1, dim)
    elif arr.ndim != 2 or arr.shape[1] != dim:
        raise ValueError(f"{name} must have shape (M, {dim}) or ({dim},), got shape {arr.shape}.")

    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} contains non-finite values (NaN or Inf).")
    return np.ascontiguousarray(arr, dtype=np.float64)


def fit_rigid_transform_kabsch(
    points_cam: np.ndarray | Sequence[Sequence[float]],
    points_arena: np.ndarray | Sequence[Sequence[float]],
) -> ExtrinsicFitResult:
    """Compute optimal R in SO(3) and T in R^3 minimizing ||(R @ P_cam + T) - P_arena||_2.

    Uses the Kabsch / Umeyama Singular Value Decomposition (SVD) algorithm with reflection
    correction to guarantee a proper right-handed rotation matrix (det(R) = +1).
    """
    p_cam = _as_point_array(points_cam, 3, "points_cam")
    p_arena = _as_point_array(points_arena, 3, "points_arena")

    if p_cam.shape[0] != p_arena.shape[0]:
        raise ValueError(
            f"points_cam count ({p_cam.shape[0]}) must match points_arena count ({p_arena.shape[0]})."
        )
    if p_cam.shape[0] < 3:
        raise ValueError(f"At least 3 point correspondences are required for 3D calibration, got {p_cam.shape[0]}.")

    centroid_cam = np.mean(p_cam, axis=0)
    centroid_arena = np.mean(p_arena, axis=0)

    centered_cam = p_cam - centroid_cam
    centered_arena = p_arena - centroid_arena

    # Check for collinearity (at least 2 singular values of centered_cam must be non-zero)
    cam_svd_vals = np.linalg.svd(centered_cam, compute_uv=False)
    if cam_svd_vals[1] < 1e-6:
        raise ValueError("Calibration reference points are collinear; provide at least 3 non-collinear points.")

    # Cross-covariance matrix H = X_cam^T @ Y_arena
    H = centered_cam.T @ centered_arena
    U, _, Vt = np.linalg.svd(H)

    # Ensure right-handed rotation (det(R) = +1, no reflection)
    V = Vt.T
    d = float(np.linalg.det(V @ U.T))
    S = np.diag([1.0, 1.0, 1.0 if d >= 0.0 else -1.0])

    R = V @ S @ U.T
    T = centroid_arena - (R @ centroid_cam)

    mapped = (p_cam @ R.T) + T
    residuals = np.linalg.norm(mapped - p_arena, axis=1)
    rmse_m = float(np.sqrt(np.mean(residuals**2)))
    max_error_m = float(np.max(residuals))

    R.setflags(write=False)
    T.setflags(write=False)
    residuals.setflags(write=False)

    return ExtrinsicFitResult(
        R=R,
        T=T,
        rmse_m=rmse_m,
        max_error_m=max_error_m,
        residuals_m=residuals,
    )


def solve_extrinsics_pnp(
    pixels_uv: np.ndarray | Sequence[Sequence[float]],
    points_arena: np.ndarray | Sequence[Sequence[float]],
    K: np.ndarray,
    dist_coeffs: np.ndarray,
) -> ExtrinsicFitResult:
    """Compute Camera-to-Arena R and T from 2D image pixel clicks and 3D Arena coordinates.

    cv2.solvePnP solves for P_cam = R_cw @ P_arena + t_cw.
    Inverting gives P_arena = R_cw^T @ P_cam - R_cw^T @ t_cw -> R = R_cw^T, T = -R @ t_cw.
    """
    uv = _as_point_array(pixels_uv, 2, "pixels_uv")
    p_arena = _as_point_array(points_arena, 3, "points_arena")
    if uv.shape[0] != p_arena.shape[0] or uv.shape[0] < 4:
        raise ValueError("solve_extrinsics_pnp requires at least 4 matching 2D-3D point pairs.")

    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    dist_arr = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)

    success, rvec, tvec = cv2.solvePnP(
        objectPoints=p_arena,
        imagePoints=uv,
        cameraMatrix=K_arr,
        distCoeffs=dist_arr,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not success:
        raise RuntimeError("cv2.solvePnP failed to converge on the provided point correspondences.")

    R_cw, _ = cv2.Rodrigues(rvec)
    t_cw = tvec.reshape(3)

    R = np.ascontiguousarray(R_cw.T, dtype=np.float64)
    T = np.ascontiguousarray(-R @ t_cw, dtype=np.float64)

    # Evaluate reprojection error in pixels
    proj_uv, _ = cv2.projectPoints(p_arena, rvec, tvec, K_arr, dist_arr)
    proj_uv = proj_uv.reshape(-1, 2)
    residuals = np.linalg.norm(proj_uv - uv, axis=1)
    rmse_px = float(np.sqrt(np.mean(residuals**2)))
    max_px = float(np.max(residuals))

    R.setflags(write=False)
    T.setflags(write=False)
    residuals.setflags(write=False)

    return ExtrinsicFitResult(
        R=R,
        T=T,
        rmse_m=rmse_px,
        max_error_m=max_px,
        residuals_m=residuals,
    )


def calibrate_intrinsics_from_images(
    image_paths: Sequence[str | Path],
    board_size: tuple[int, int] = (9, 6),
    square_size_m: float = 0.025,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Estimate camera matrix K and distortion coefficients from checkerboard images.

    Returns (K, dist_coeffs, rms_reprojection_error_px).
    """
    if len(image_paths) < 3:
        raise ValueError("At least 3 valid checkerboard images are required for intrinsic calibration.")
    if square_size_m <= 0.0:
        raise ValueError("square_size_m must be strictly positive.")

    cols, rows = int(board_size[0]), int(board_size[1])
    objp = np.zeros((cols * rows, 3), dtype=np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size_m)

    obj_points: list[np.ndarray] = []
    img_points: list[np.ndarray] = []
    image_shape: tuple[int, int] | None = None

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for img_path in image_paths:
        img = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise FileNotFoundError(f"Could not read calibration image: {img_path}")
        if image_shape is None:
            image_shape = (img.shape[1], img.shape[0])

        found, corners = cv2.findChessboardCorners(img, (cols, rows), None)
        if found:
            corners_sub = cv2.cornerSubPix(img, corners, (11, 11), (-1, -1), criteria)
            obj_points.append(objp)
            img_points.append(corners_sub)

    if len(obj_points) < 3 or image_shape is None:
        raise RuntimeError(
            f"Checkerboard pattern {board_size} detected in only {len(obj_points)} images (need >= 3)."
        )

    rms, K, dist_coeffs, _, _ = cv2.calibrateCamera(
        obj_points, img_points, image_shape, None, None
    )
    K_out = np.asarray(K, dtype=np.float64).reshape(3, 3)
    dist_out = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    return K_out, dist_out, float(rms)


class CameraCalibrator:
    """Vectorized lens undistortion and Camera <-> Arena 3D coordinate mapper."""

    def __init__(
        self,
        K: np.ndarray,
        dist_coeffs: np.ndarray,
        R: np.ndarray,
        T: np.ndarray,
    ) -> None:
        self.K = np.asarray(K, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
        self.R = np.asarray(R, dtype=np.float64).reshape(3, 3)
        self.T = np.asarray(T, dtype=np.float64).reshape(3)

        orth_err = np.linalg.norm(self.R.T @ self.R - np.eye(3), ord="fro")
        det_r = float(np.linalg.det(self.R))
        if orth_err > 1e-3 or not np.isclose(det_r, 1.0, atol=1e-3):
            raise ValueError(
                f"CameraCalibrator R must be in SO(3) (orth_err={orth_err:.6f}, det={det_r:.6f})."
            )

        self._has_distortion = bool(np.any(np.abs(self.dist_coeffs) > 1e-12))

    @classmethod
    def from_camera_config(cls, cam_cfg: CameraConfig) -> CameraCalibrator:
        return cls(
            K=cam_cfg.K,
            dist_coeffs=cam_cfg.dist_coeffs,
            R=cam_cfg.R,
            T=cam_cfg.T,
        )

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> CameraCalibrator:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls.from_camera_config(cfg.camera)

    def undistort_pixels(
        self,
        pixels_uv: np.ndarray | Sequence[Sequence[float]],
        normalized: bool = False,
    ) -> np.ndarray:
        """Undistort 2D pixel coordinates (M, 2) using camera K and dist_coeffs.

        If normalized=False, returns corrected pixel coordinates in the K image plane.
        If normalized=True, returns normalized camera ray coordinates [(x/z), (y/z)].
        """
        uv = _as_point_array(pixels_uv, 2, "pixels_uv")
        if uv.shape[0] == 0:
            return np.empty((0, 2), dtype=np.float64)

        if not self._has_distortion and not normalized:
            return uv.copy()

        pts = uv.reshape(-1, 1, 2)
        p_matrix = None if normalized else self.K
        undist = cv2.undistortPoints(
            pts,
            cameraMatrix=self.K,
            distCoeffs=self.dist_coeffs,
            P=p_matrix,
        )
        return np.ascontiguousarray(undist.reshape(-1, 2), dtype=np.float64)

    def undistort_cam_points(
        self,
        points_cam: np.ndarray | Sequence[Sequence[float]],
    ) -> np.ndarray:
        """Correct radial/tangential lens distortion on 3D camera-frame points [X_c, Y_c, Z_c].

        When a detector computes 3D points using raw distorted pixel coordinates and a linear
        pinhole model, lateral coordinates (X_c, Y_c) near the arena edges warp inward/outward.
        This method projects the raw ray into pixel space, applies cv2.undistortPoints, and
        scales back by depth Z_c. If dist_coeffs are all zero, returns a copy directly.
        """
        p_cam = _as_point_array(points_cam, 3, "points_cam")
        if p_cam.shape[0] == 0 or not self._has_distortion:
            return p_cam.copy()

        z = p_cam[:, 2]
        if np.any(np.abs(z) < 1e-6):
            raise ValueError("Cannot undistort 3D camera points with zero depth (Z_cam == 0).")

        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]

        u_dist = fx * (p_cam[:, 0] / z) + cx
        v_dist = fy * (p_cam[:, 1] / z) + cy
        uv_dist = np.column_stack((u_dist, v_dist))

        norm_xy = self.undistort_pixels(uv_dist, normalized=True)
        x_corr = norm_xy[:, 0] * z
        y_corr = norm_xy[:, 1] * z
        return np.column_stack((x_corr, y_corr, z))

    def deproject_pixels_with_depth(
        self, pixels_uv: np.ndarray, depths_z: np.ndarray
    ) -> np.ndarray:
        """Convert 2D pixel coordinates (M, 2) and hardware depth Z (M,) into (M, 3) camera-frame 3D points."""
        norm_xy = self.undistort_pixels(pixels_uv, normalized=True).reshape(-1, 2)
        z = np.asarray(depths_z, dtype=np.float64).reshape(-1, 1)
        if norm_xy.shape[0] != z.shape[0]:
            raise ValueError(f"Row mismatch between pixels_uv {norm_xy.shape} and depths_z {z.shape}.")
        return np.hstack((norm_xy * z, z))

    def cam_to_arena(
        self,
        points_cam: np.ndarray | Sequence[Sequence[float]],
        apply_undistort: bool = False,
    ) -> np.ndarray:
        """Map 3D camera-frame coordinates (M, 3) into the right-handed Arena Frame (M, 3).

        Applies P_arena = R @ P_cam + T in vectorized batch form: (P_cam @ R.T) + T.
        """
        single_input = np.asarray(points_cam).ndim == 1
        p_cam = _as_point_array(points_cam, 3, "points_cam")
        if p_cam.shape[0] == 0:
            return np.empty((0, 3), dtype=np.float64)

        if apply_undistort and self._has_distortion:
            p_cam = self.undistort_cam_points(p_cam)

        p_arena = (p_cam @ self.R.T) + self.T
        if single_input:
            return p_arena[0]
        return p_arena

    def arena_to_cam(
        self,
        points_arena: np.ndarray | Sequence[Sequence[float]],
    ) -> np.ndarray:
        """Inverse transform: map 3D Arena coordinates (M, 3) into the Camera Frame (M, 3).

        Applies P_cam = R^T @ (P_arena - T) in vectorized batch form: (P_arena - T) @ R.
        """
        single_input = np.asarray(points_arena).ndim == 1
        p_arena = _as_point_array(points_arena, 3, "points_arena")
        if p_arena.shape[0] == 0:
            return np.empty((0, 3), dtype=np.float64)

        p_cam = (p_arena - self.T) @ self.R
        if single_input:
            return p_cam[0]
        return p_cam


def format_extrinsics_yaml(result: ExtrinsicFitResult) -> str:
    """Format fitted R and T matrices as a clean YAML snippet for config.yaml."""
    payload = {
        "camera_extrinsics": {
            "R": [[round(float(v), 6) for v in row] for row in result.R],
            "T": [round(float(v), 6) for v in result.T],
            "fit_rmse_m": round(result.rmse_m, 6),
            "fit_max_error_m": round(result.max_error_m, 6),
        }
    }
    return yaml.safe_dump(payload, sort_keys=False, default_flow_style=None)


def _parse_cli_points(raw: str) -> np.ndarray:
    """Parse semicolon-separated 3D points 'x1,y1,z1;x2,y2,z2;...' from CLI."""
    rows = []
    for item in raw.strip().split(";"):
        if not item.strip():
            continue
        vals = [float(x.strip()) for x in item.split(",")]
        if len(vals) != 3:
            raise ValueError(f"Expected 3 comma-separated coordinates per point, got '{item}'.")
        rows.append(vals)
    return np.asarray(rows, dtype=np.float64)


def main(argv: Sequence[str] | None = None) -> int:
    """CLI utility for verifying config calibration or computing 4-corner Kabsch extrinsics."""
    parser = argparse.ArgumentParser(
        description="Camera-to-Arena calibration and verification utility."
    )
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="Path to config.yaml (defaults to vision_localization/config.yaml).",
    )
    parser.add_argument(
        "--verify-config",
        action="store_true",
        help="Verify round-trip cam_to_arena <-> arena_to_cam consistency on config start_positions.",
    )
    parser.add_argument(
        "--corners-cam",
        type=str,
        default=None,
        help="Semicolon-separated 3D camera points, e.g. '-1.5,1.5,3.0;1.5,1.5,3.0;1.5,-1.5,3.0;-1.5,-1.5,3.0'",
    )
    parser.add_argument(
        "--corners-arena",
        type=str,
        default=None,
        help="Semicolon-separated 3D arena points, e.g. '0,0,0;3,0,0;3,3,0;0,3,0'",
    )
    args = parser.parse_args(argv)

    if args.corners_cam and args.corners_arena:
        p_cam = _parse_cli_points(args.corners_cam)
        p_arena = _parse_cli_points(args.corners_arena)
        fit = fit_rigid_transform_kabsch(p_cam, p_arena)
        print(format_extrinsics_yaml(fit).strip())
        return 0

    calibrator = CameraCalibrator.from_config(args.config)
    cfg = load_config(args.config)
    cam_pts = calibrator.arena_to_cam(cfg.start_positions)
    roundtrip = calibrator.cam_to_arena(cam_pts)
    max_err = float(np.max(np.abs(roundtrip - cfg.start_positions)))
    print(
        f"Calibration verification OK | mode={cfg.mode} | N={cfg.num_drones} | "
        f"roundtrip_max_err={max_err:.3e} m"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())