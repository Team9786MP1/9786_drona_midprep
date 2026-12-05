"""WhyCon ring-marker detector: 3D positions from one ordinary RGB camera (for a USB webcam such as the Lenovo FHD WC).

A WhyCon marker is a black ring with a white disc in its centre, printed at a known size and
fixed flat on top of each drone. A circle of known diameter appears in the image as an ellipse,
and that ellipse alone fixes the circle's 3D position in the camera frame. No depth camera is
needed: the apparent size of the ring supplies the distance.

Pipeline per frame
    1. Adaptive threshold -> dark blobs that contain one bright hole (ring candidates).
    2. Per candidate: measure its own black and white levels, re-threshold at the midpoint
       (sub-pixel accurate outline), and take area and second moments of the filled outline.
    3. Shape tests: outline is an ellipse, hole/ring area ratio matches the printed marker.
    4. Ellipse outline -> lens-undistorted normalised coordinates -> conic -> 3D circle centre.
    5. Camera frame -> Arena frame with the existing CameraCalibrator (P_arena = R @ P_cam + T).

WhyCon markers carry no identity. Detections are returned unlabelled, exactly what
LocalizationPipeline.lock_ids() and process_frame() expect: identities are bound once on the
launch pads and then maintained by the tracker.

Utilities
    python -m vision_localization.whycon --make-marker marker.svg      printable marker (true size)
    python -m vision_localization.whycon --image frame.png --show      run the detector on one image
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

from vision_localization.calibration import CameraCalibrator
from vision_localization.config import LocalizationConfig, WhyConConfig, load_config
from vision_localization.detector import Detector, FrameDetections

_OUTLINE_SAMPLES = 72


@dataclass(frozen=True)
class WhyConMarker:
    """One detected WhyCon marker."""

    position_cam: np.ndarray    # (3,) circle centre in the camera optical frame (m)
    normal_cam: np.ndarray      # (3,) unit normal of the marker plane, pointing towards the camera
    center_px: np.ndarray       # (2,) centre of the outer ellipse in the raw image (px)
    axes_px: np.ndarray         # (2,) semi-major and semi-minor axis of the outer ellipse (px)
    angle_rad: float            # Direction of the major axis in the image (rad)
    contrast: float             # White minus black grey level measured on the marker
    shape_error: float          # Deviation of the outline from a perfect ellipse (0 = perfect)


# --------------------------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------------------------
def fit_conic(points_xy: np.ndarray) -> np.ndarray:
    """Least-squares conic through (M, 2) points. Returns symmetric Q with [x, y, 1] Q [x, y, 1]^T = 0."""
    pts = np.asarray(points_xy, dtype=np.float64).reshape(-1, 2)
    if pts.shape[0] < 6:
        raise ValueError("fit_conic needs at least 6 points.")
    mean = pts.mean(axis=0)
    scale = float(np.abs(pts - mean).max())
    if scale <= 0.0:
        raise ValueError("fit_conic received coincident points.")
    x, y = ((pts - mean) / scale).T
    design = np.column_stack((x * x, x * y, y * y, x, y, np.ones_like(x)))
    a, b, c, d, e, f = np.linalg.svd(design, full_matrices=False)[2][-1]
    q_norm = np.array([[a, b / 2, d / 2], [b / 2, c, e / 2], [d / 2, e / 2, f]])
    # Undo the conditioning transform p_norm = H @ p.
    h = np.array([[1 / scale, 0, -mean[0] / scale], [0, 1 / scale, -mean[1] / scale], [0, 0, 1.0]])
    return h.T @ q_norm @ h


def circle_pose_from_conic(
    conic: np.ndarray,
    radius_m: float,
    expected_normal_cam: np.ndarray | Sequence[float] | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """3D centre and plane normal of a circle of known radius from its image conic.

    `conic` is expressed in normalised camera coordinates (x/z, y/z). A circle seen in
    perspective has two mathematically valid poses whose centres differ by about a millimetre
    and whose normals differ; `expected_normal_cam` (for an overhead camera: Arena +Z expressed
    in the camera frame) selects the right one.
    """
    q = np.asarray(conic, dtype=np.float64).reshape(3, 3)
    q = (q + q.T) / 2.0
    values, vectors = np.linalg.eigh(q)
    if int(np.sum(values > 0)) == 1:            # normalise the sign: two positive, one negative
        values, vectors = np.linalg.eigh(-q)
    if int(np.sum(values > 0)) != 2 or np.min(np.abs(values)) <= 0.0:
        raise ValueError("Conic is not the image of a circle (it is not an ellipse).")
    order = np.argsort(values)[::-1]
    l1, l2, l3 = values[order]
    v = vectors[:, order]
    g = math.sqrt(max(l1 - l2, 0.0) / (l1 - l3))
    h = math.sqrt((l2 - l3) / (l1 - l3))
    z0 = l2 * float(radius_m) / math.sqrt(-l1 * l3)

    candidates = []
    for sign in (1.0, -1.0):
        centre = z0 * (v @ np.array([sign * (l3 / l2) * g, 0.0, -(l1 / l2) * h]))
        normal = v @ np.array([sign * g, 0.0, -h])
        if centre[2] < 0.0:
            centre, normal = -centre, -normal
        if float(normal @ centre) > 0.0:        # make the normal face the camera
            normal = -normal
        candidates.append((centre, normal / np.linalg.norm(normal)))

    if expected_normal_cam is None:
        expected = -candidates[0][0] / np.linalg.norm(candidates[0][0])   # facing the camera
    else:
        expected = np.asarray(expected_normal_cam, dtype=np.float64).reshape(3)
        expected = expected / np.linalg.norm(expected)
    return max(candidates, key=lambda item: float(item[1] @ expected))


def _ellipse_from_mask(mask: np.ndarray) -> tuple[float, np.ndarray, np.ndarray, np.ndarray] | None:
    """Area, centre, semi-axes (major, minor) and axis directions of a filled binary blob."""
    m = cv2.moments(mask, binaryImage=True)
    area = m["m00"]
    if area < 12.0:
        return None
    centre = np.array([m["m10"] / area, m["m01"] / area])
    # +1/12: every pixel is a unit square, not a point.
    cov = np.array([[m["mu20"], m["mu11"]], [m["mu11"], m["mu02"]]]) / area + np.eye(2) / 12.0
    values, vectors = np.linalg.eigh(cov)
    if values[0] <= 0.0:
        return None
    axes = 2.0 * np.sqrt(values[::-1])                       # filled ellipse: var = (semi-axis)^2 / 4
    axes = axes * math.sqrt(area / (math.pi * axes[0] * axes[1]))   # size from the area, shape from moments
    return float(area), centre, axes, vectors[:, ::-1]


# --------------------------------------------------------------------------------------------
# Detector
# --------------------------------------------------------------------------------------------
class WhyConDetector(Detector):
    """Finds WhyCon markers in a grey or BGR image and returns their unlabelled 3D positions."""

    def __init__(self, calibrator: CameraCalibrator, whycon_cfg: WhyConConfig | None = None) -> None:
        self.calibrator = calibrator
        self.cfg = whycon_cfg if whycon_cfg is not None else WhyConConfig()
        self.radius_m = self.cfg.outer_diameter_m / 2.0
        self.area_ratio = (self.cfg.inner_diameter_m / self.cfg.outer_diameter_m) ** 2
        # Arena +Z (markers face up) expressed in the camera frame.
        self.expected_normal_cam = self.calibrator.R.T @ np.array([0.0, 0.0, 1.0])
        self._min_area = math.pi * (self.cfg.min_outer_px / 2.0) ** 2 * 0.6
        self._max_area = math.pi * (self.cfg.max_outer_px / 2.0) ** 2 * 1.2
        self.last_markers: list[WhyConMarker] = []

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None) -> WhyConDetector:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(calibrator=CameraCalibrator.from_config(cfg), whycon_cfg=cfg.whycon)

    # ----- image -> markers -----
    def detect_markers(self, image: np.ndarray) -> list[WhyConMarker]:
        """Return every WhyCon marker found in one raw (distorted) camera image."""
        if image is None or image.ndim not in (2, 3):
            raise ValueError("detect_markers expects a grey (H, W) or BGR (H, W, 3) image.")
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if gray.dtype != np.uint8:
            gray = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        cfg = self.cfg
        smooth = cv2.GaussianBlur(gray, (cfg.blur_px, cfg.blur_px), 0) if cfg.blur_px > 1 else gray
        block = min(cfg.threshold_block_px, (min(gray.shape) // 2) * 2 - 1)
        binary = cv2.adaptiveThreshold(
            smooth, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, max(block, 3), cfg.threshold_offset
        )
        contours, hierarchy = cv2.findContours(binary, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        markers: list[WhyConMarker] = []
        if hierarchy is None:
            self.last_markers = markers
            return markers

        height, width = gray.shape
        for index, outer in enumerate(contours):
            _, _, child, parent = hierarchy[0][index]
            if parent != -1 or child == -1:                 # need a dark blob that has a hole
                continue
            outer_area = cv2.contourArea(outer)
            if not self._min_area <= outer_area <= self._max_area:
                continue
            x, y, w, h = cv2.boundingRect(outer)
            if x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1:
                continue                                    # cut by the image border: size is unreliable
            inner, inner_area = None, 0.0
            while child != -1:                              # largest hole = the white centre disc
                area = cv2.contourArea(contours[child])
                if area > inner_area:
                    inner, inner_area = contours[child], area
                child = hierarchy[0][child][0]
            if inner is None or not 0.3 * self.area_ratio <= inner_area / outer_area <= 3.0 * self.area_ratio:
                continue
            marker = self._measure(gray, outer, inner, (x, y, w, h))
            if marker is not None:
                markers.append(marker)
        self.last_markers = markers
        return markers

    def _measure(self, gray, outer, inner, rect) -> WhyConMarker | None:
        cfg = self.cfg
        x, y, w, h = rect
        pad = max(3, int(0.25 * max(w, h)))
        x0, y0 = max(0, x - pad), max(0, y - pad)
        x1, y1 = min(gray.shape[1], x + w + pad), min(gray.shape[0], y + h + pad)
        patch = gray[y0:y1, x0:x1]
        offset = (-x0, -y0)

        # Grey levels of this marker's own ring and centre disc.
        filled = np.zeros(patch.shape, np.uint8)
        hole = np.zeros(patch.shape, np.uint8)
        cv2.drawContours(filled, [outer], -1, 255, cv2.FILLED, offset=offset)
        cv2.drawContours(hole, [inner], -1, 255, cv2.FILLED, offset=offset)
        ring = cv2.subtract(filled, hole)
        kernel = np.ones((3, 3), np.uint8)
        ring_core, hole_core = cv2.erode(ring, kernel), cv2.erode(hole, kernel)
        ring_pixels = patch[(ring_core if cv2.countNonZero(ring_core) >= 8 else ring) > 0]
        hole_pixels = patch[(hole_core if cv2.countNonZero(hole_core) >= 4 else hole) > 0]
        if ring_pixels.size == 0 or hole_pixels.size == 0:
            return None
        black, white = float(np.median(ring_pixels)), float(np.median(hole_pixels))
        contrast = white - black
        if contrast < cfg.min_contrast:
            return None

        # Midpoint threshold places the outline on the true black/white edge (sub-pixel).
        # Only the candidate and a 2 px rim are considered, so a floor darker than the
        # midpoint cannot leak in across the marker's white margin.
        level = (black + white) / 2.0
        reach = cv2.dilate(filled, np.ones((5, 5), np.uint8))
        dark = cv2.bitwise_and((patch < level).astype(np.uint8) * 255, reach)
        blobs, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        seed = (float(inner[:, 0, 0].mean() - x0), float(inner[:, 0, 1].mean() - y0))
        outline = None
        for blob in blobs:
            if cv2.pointPolygonTest(blob, seed, False) >= 0:
                outline = blob
                break
        if outline is None:
            return None
        bx, by, bw, bh = cv2.boundingRect(outline)
        if bx == 0 or by == 0 or bx + bw >= patch.shape[1] or by + bh >= patch.shape[0]:
            return None                                     # merged with something darker around it
        solid = np.zeros(patch.shape, np.uint8)
        cv2.drawContours(solid, [outline], -1, 255, cv2.FILLED)
        rim = cv2.subtract(reach, cv2.erode(reach, kernel))
        if cv2.countNonZero(cv2.bitwise_and(solid, rim)) > 0.15 * cv2.countNonZero(rim):
            return None                                     # no white margin: the ring edge is not visible
        ellipse = _ellipse_from_mask(solid)
        if ellipse is None:
            return None
        area, centre, axes, directions = ellipse
        if not cfg.min_outer_px <= 2.0 * axes[0] <= cfg.max_outer_px or axes[1] / axes[0] < cfg.min_axis_ratio:
            return None

        # The outline must be an ellipse (rejects squares, ArUco tags, shadows, drone arms).
        rel = (outline.reshape(-1, 2).astype(np.float64) - centre) @ directions
        radial = np.hypot(rel[:, 0] / axes[0], rel[:, 1] / axes[1])
        # Outline pixels are the outermost dark pixels: about half a pixel inside the true edge.
        shape_error = float(np.percentile(np.abs(radial - 1.0 + 0.5 / axes[1]), 90))
        if shape_error > cfg.max_shape_error + 0.7 / axes[1]:
            return None

        # The white centre must have the printed proportion of the whole marker.
        bright_inside = cv2.countNonZero(cv2.bitwise_and(solid, cv2.bitwise_not(dark)))
        if abs(bright_inside / area / self.area_ratio - 1.0) > cfg.area_ratio_tolerance + 4.0 / axes[1]:
            return None

        # Ellipse outline (raw pixels) -> undistorted normalised coordinates -> conic -> 3D pose.
        t = np.linspace(0.0, 2.0 * math.pi, _OUTLINE_SAMPLES, endpoint=False)
        centre_px = centre + np.array([x0, y0], dtype=np.float64)
        samples = centre_px + np.outer(np.cos(t) * axes[0], directions[:, 0]) + np.outer(np.sin(t) * axes[1], directions[:, 1])
        normalised = self.calibrator.undistort_pixels(samples, normalized=True)
        try:
            position, normal = circle_pose_from_conic(fit_conic(normalised), self.radius_m, self.expected_normal_cam)
        except (ValueError, np.linalg.LinAlgError):
            return None
        if not np.all(np.isfinite(position)) or position[2] <= 0.0:
            return None
        return WhyConMarker(
            position_cam=position,
            normal_cam=normal,
            center_px=centre_px,
            axes_px=axes.copy(),
            angle_rad=float(math.atan2(directions[1, 0], directions[0, 0])),
            contrast=contrast,
            shape_error=shape_error,
        )

    # ----- markers -> positions -----
    def camera_points(self, image: np.ndarray) -> np.ndarray:
        """(M, 3) marker centres in the camera optical frame (lens distortion already removed)."""
        markers = self.detect_markers(image)
        if not markers:
            return np.empty((0, 3), dtype=np.float64)
        return np.array([m.position_cam for m in markers], dtype=np.float64)

    def arena_points(self, image: np.ndarray) -> np.ndarray:
        """(M, 3) drone body positions in the Arena frame."""
        points = self.camera_points(image)
        if points.shape[0] == 0:
            return points
        arena = self.calibrator.cam_to_arena(points, apply_undistort=False)
        arena[:, 2] -= self.cfg.marker_offset_z_m
        return np.ascontiguousarray(arena, dtype=np.float64)

    def detect(self, image: np.ndarray, capture_ts: float, now_ts: float | None = None) -> FrameDetections:
        """Detector interface: one image in, an unlabelled Arena-frame FrameDetections packet out."""
        cap_t = float(capture_ts)
        return FrameDetections(
            points_arena=self.arena_points(image),
            capture_ts=cap_t,
            now_ts=float(now_ts) if now_ts is not None else cap_t,
        )

    # ----- debugging -----
    def draw(self, image: np.ndarray, labels: Sequence[str] | None = None) -> np.ndarray:
        """Copy of `image` with the markers of the last detect call outlined."""
        canvas = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        for i, marker in enumerate(self.last_markers):
            centre = (int(round(marker.center_px[0])), int(round(marker.center_px[1])))
            axes = (int(round(marker.axes_px[0])), int(round(marker.axes_px[1])))
            cv2.ellipse(canvas, centre, axes, math.degrees(marker.angle_rad), 0, 360, (0, 220, 0), 2)
            text = labels[i] if labels is not None and i < len(labels) else "z=%.2f m" % marker.position_cam[2]
            cv2.putText(canvas, text, (centre[0] + axes[0] + 4, centre[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 220, 0), 1, cv2.LINE_AA)
        return canvas


# --------------------------------------------------------------------------------------------
# Printable marker and command line
# --------------------------------------------------------------------------------------------
def marker_svg(outer_diameter_m: float = 0.122, inner_diameter_m: float = 0.050, margin_m: float = 0.015) -> str:
    """SVG text of one marker at true size. The white margin is part of the marker: keep it when cutting."""
    side = (outer_diameter_m + 2 * margin_m) * 1000.0
    half = side / 2.0
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{side:.2f}mm" height="{side:.2f}mm" '
        f'viewBox="0 0 {side:.2f} {side:.2f}">\n'
        f'  <rect width="{side:.2f}" height="{side:.2f}" fill="white"/>\n'
        f'  <circle cx="{half:.2f}" cy="{half:.2f}" r="{outer_diameter_m * 500:.2f}" fill="black"/>\n'
        f'  <circle cx="{half:.2f}" cy="{half:.2f}" r="{inner_diameter_m * 500:.2f}" fill="white"/>\n'
        f'</svg>\n'
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="WhyCon marker utility.")
    parser.add_argument("--config", type=str, default=None, help="Path to config.yaml.")
    parser.add_argument("--make-marker", type=str, default=None, metavar="FILE.svg",
                        help="Write a printable marker at the size given in the config (print at 100%% scale).")
    parser.add_argument("--image", type=str, default=None, help="Run the detector on one image file.")
    parser.add_argument("--show", action="store_true", help="With --image: display the annotated result.")
    args = parser.parse_args(argv)
    cfg = load_config(args.config)

    if args.make_marker:
        Path(args.make_marker).write_text(marker_svg(cfg.whycon.outer_diameter_m, cfg.whycon.inner_diameter_m))
        print(f"Wrote {args.make_marker}: print at 100% scale, then check the black ring measures "
              f"{cfg.whycon.outer_diameter_m * 1000:.0f} mm across.")
        return 0
    if args.image:
        image = cv2.imread(args.image)
        if image is None:
            raise SystemExit(f"Cannot read image: {args.image}")
        detector = WhyConDetector.from_config(cfg)
        arena = detector.arena_points(image)
        print(f"{len(arena)} marker(s) found")
        for marker, point in zip(detector.last_markers, arena):
            print("  pixel (%.1f, %.1f)  camera %s m  arena %s m" % (
                marker.center_px[0], marker.center_px[1],
                np.round(marker.position_cam, 3).tolist(), np.round(point, 3).tolist()))
        if args.show:
            cv2.imshow("whycon", detector.draw(image))
            cv2.waitKey(0)
        return 0
    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())