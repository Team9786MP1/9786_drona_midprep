"""Tests for the WhyCon detector on rendered images of a 70-degree webcam (pytest).

The images are synthetic: a pinhole camera with lens distortion looks straight down at
flat ring markers. They check the geometry and the detector logic. They do not replace a
measurement with the real camera, lighting and markers.

    python -m pytest -q vision_localization/test_whycon.py
"""

from __future__ import annotations

import copy
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

if __package__ is None or __package__ == "":
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision_localization.config import DEFAULT_CONFIG_PATH, LocalizationConfig
from vision_localization.pipeline import LocalizationPipeline
from vision_localization.whycon import WhyConDetector, circle_pose_from_conic, fit_conic, marker_svg

WIDTH, HEIGHT = 1280, 720
FOCAL = 907.0                        # 1280 px wide at about 70 degrees horizontal field of view
CAMERA_HEIGHT = 3.0                  # metres above the floor, looking straight down
DISTORTION = [0.09, -0.19, 0.001, -0.001, 0.05]
OUTER, INNER = 0.122, 0.050


def make_config(num_drones: int = 4, start_positions=None) -> LocalizationConfig:
    """Arena centred under the camera, 70-degree webcam intrinsics, standard 122 mm marker."""
    data = copy.deepcopy(yaml.safe_load(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8")))
    if start_positions is None:
        start_positions = [[-0.6 + 0.4 * i, -0.3, 0.0] for i in range(num_drones)]
    data.update({"mode": "hardware", "num_drones": num_drones, "start_positions": start_positions})
    data["arena_bounds"] = {"x_min": -1.5, "x_max": 1.5, "y_min": -1.5, "y_max": 1.5, "z_min": -0.1, "z_max": 2.5}
    data["camera"].update({
        "resolution": [WIDTH, HEIGHT],
        "K": [[FOCAL, 0.0, WIDTH / 2], [0.0, FOCAL, HEIGHT / 2], [0.0, 0.0, 1.0]],
        "dist_coeffs": DISTORTION,
        "R": [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
        "T": [0.0, 0.0, CAMERA_HEIGHT],
    })
    data["whycon"] = {"outer_diameter_m": OUTER, "inner_diameter_m": INNER}
    return LocalizationConfig.from_dict(data)


def render(cfg: LocalizationConfig, markers, noise: float = 2.0, seed: int = 0, extra=None) -> np.ndarray:
    """Grey image of ring markers. Each marker is (arena_xyz, roll_rad, pitch_rad).

    `extra(u, v)` may return (normal, centre_arena, paint) for additional flat shapes.
    Rendering is exact ray casting through the distorted lens with 4x4 samples per pixel.
    """
    rng = np.random.default_rng(seed)
    cam = cfg.camera
    image = np.full((HEIGHT, WIDTH), 135.0)
    image += 12.0 * np.sin(np.arange(WIDTH) / 190.0)[None, :]            # uneven lighting
    sub = 4
    shapes = [(xyz, roll, pitch, "ring") for xyz, roll, pitch in markers] + list(extra or [])
    for xyz, roll, pitch, kind in shapes:
        centre_cam = cam.R.T @ (np.asarray(xyz, dtype=float) - cam.T)
        rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]])
        ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
        axes_cam = cam.R.T @ (ry @ rx)                                    # marker x, y, normal in camera frame
        pixel, _ = cv2.projectPoints(centre_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3), cam.K, cam.dist_coeffs)
        cu, cv = pixel.reshape(2)
        reach = int(FOCAL * 0.11 / centre_cam[2]) + 4
        u0, u1 = max(0, int(cu) - reach), min(WIDTH, int(cu) + reach + 1)
        v0, v1 = max(0, int(cv) - reach), min(HEIGHT, int(cv) + reach + 1)
        if u1 <= u0 or v1 <= v0:
            continue
        steps = (np.arange(sub) + 0.5) / sub - 0.5
        uu = (np.arange(u0, u1)[:, None] + steps[None, :]).reshape(-1)
        vv = (np.arange(v0, v1)[:, None] + steps[None, :]).reshape(-1)
        grid_u, grid_v = np.meshgrid(uu, vv)
        rays = cv2.undistortPoints(np.column_stack((grid_u.ravel(), grid_v.ravel())).reshape(-1, 1, 2),
                                   cam.K, cam.dist_coeffs).reshape(-1, 2)
        rays = np.column_stack((rays, np.ones(len(rays))))
        normal = axes_cam[:, 2]
        hit = rays * ((centre_cam @ normal) / (rays @ normal))[:, None] - centre_cam
        px, py = hit @ axes_cam[:, 0], hit @ axes_cam[:, 1]
        radius = np.hypot(px, py)
        patch = image[v0:v1, u0:u1]
        base = np.repeat(np.repeat(patch, sub, axis=0), sub, axis=1).ravel()
        if kind == "ring":
            paper = np.maximum(np.abs(px), np.abs(py)) <= OUTER / 2 + 0.015
            base = np.where(paper, 225.0, base)
            base = np.where(radius <= OUTER / 2, 28.0, base)
            base = np.where(radius <= INNER / 2, 225.0, base)
        elif kind == "disc":                                              # solid black disc, no hole
            base = np.where(radius <= OUTER / 2, 28.0, base)
        elif kind == "square":                                            # black square frame, white middle
            box = np.maximum(np.abs(px), np.abs(py))
            base = np.where(box <= OUTER / 2 + 0.015, 225.0, base)
            base = np.where(box <= OUTER / 2, 28.0, base)
            base = np.where(box <= INNER / 2, 225.0, base)
        image[v0:v1, u0:u1] = base.reshape((v1 - v0) * sub, (u1 - u0) * sub).reshape(
            v1 - v0, sub, u1 - u0, sub).mean(axis=(1, 3))
    image = cv2.GaussianBlur(image, (0, 0), 0.7)                          # lens blur
    image += rng.normal(0.0, noise, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


def match(found: np.ndarray, truth: np.ndarray) -> np.ndarray:
    """Error vectors found - truth after nearest-neighbour matching (one row per true point)."""
    assert len(found) == len(truth), f"expected {len(truth)} markers, found {len(found)}"
    order = [int(np.argmin(np.linalg.norm(found - t, axis=1))) for t in truth]
    assert len(set(order)) == len(truth)
    return found[order] - truth


def test_circle_pose_is_exact_on_ideal_conics() -> None:
    rng = np.random.default_rng(1)
    for _ in range(50):
        centre = np.array([rng.uniform(-1, 1), rng.uniform(-0.6, 0.6), rng.uniform(1.0, 3.5)])
        tilt, azimuth = math.radians(rng.uniform(0, 30)), rng.uniform(0, 2 * math.pi)
        normal = np.array([math.sin(tilt) * math.cos(azimuth), math.sin(tilt) * math.sin(azimuth), -math.cos(tilt)])
        u = np.cross(normal, [1.0, 0.0, 0.0])
        u /= np.linalg.norm(u)
        v = np.cross(normal, u)
        t = np.linspace(0, 2 * math.pi, 72, endpoint=False)
        points = centre + 0.061 * (np.outer(np.cos(t), u) + np.outer(np.sin(t), v))
        position, found_normal = circle_pose_from_conic(fit_conic(points[:, :2] / points[:, 2:]), 0.061, normal)
        assert np.linalg.norm(position - centre) < 1e-6
        assert np.linalg.norm(found_normal - normal) < 1e-5


def test_level_markers_floor_to_flight_height() -> None:
    cfg = make_config()
    detector = WhyConDetector.from_config(cfg)
    truth = np.array([[-0.9, -0.5, 0.0], [0.8, 0.45, 0.0], [0.0, 0.0, 0.6], [-0.55, 0.3, 1.1], [0.6, -0.25, 1.3],
                      [0.1, 0.35, 0.9]])
    image = render(cfg, [(p, 0.0, 0.0) for p in truth])
    error = match(detector.arena_points(image), truth)
    assert np.abs(error[:, :2]).max() < 0.010, error
    assert np.abs(error[:, 2]).max() < 0.030, error


def test_tilted_markers() -> None:
    cfg = make_config()
    detector = WhyConDetector.from_config(cfg)
    truth = np.array([[-0.5, 0.2, 1.0], [0.5, -0.2, 1.0], [0.0, 0.3, 0.7]])
    tilts = [(math.radians(12), 0.0), (0.0, math.radians(-15)), (math.radians(8), math.radians(8))]
    image = render(cfg, [(p, r, q) for p, (r, q) in zip(truth, tilts)], seed=3)
    error = match(detector.arena_points(image), truth)
    assert np.abs(error[:, :2]).max() < 0.010, error
    assert np.abs(error[:, 2]).max() < 0.035, error


def test_marker_offset_is_subtracted() -> None:
    data_cfg = make_config()
    offset_cfg = LocalizationConfig.from_dict({
        **copy.deepcopy(yaml.safe_load(DEFAULT_CONFIG_PATH.read_text(encoding="utf-8"))),
        "mode": "hardware"})
    assert offset_cfg.whycon.marker_offset_z_m == 0.0
    image = render(data_cfg, [([0.2, 0.1, 1.0], 0.0, 0.0)])
    plain = WhyConDetector.from_config(data_cfg).arena_points(image)
    whycon = type(data_cfg.whycon).from_dict({"outer_diameter_m": OUTER, "inner_diameter_m": INNER,
                                              "marker_offset_z_m": 0.04})
    shifted = WhyConDetector(WhyConDetector.from_config(data_cfg).calibrator, whycon).arena_points(image)
    assert np.allclose(shifted[0, :2], plain[0, :2]) and abs((plain[0, 2] - shifted[0, 2]) - 0.04) < 1e-9


def test_rejects_shapes_that_are_not_whycon() -> None:
    cfg = make_config()
    detector = WhyConDetector.from_config(cfg)
    truth = np.array([[0.0, 0.0, 0.8]])
    clutter = [([-0.6, 0.2, 0.8], 0.0, 0.0, "disc"), ([0.6, -0.2, 0.8], 0.0, 0.0, "square"),
               ([0.5, 0.35, 0.0], 0.0, 0.0, "square"), ([-0.5, -0.35, 0.0], 0.0, 0.0, "disc")]
    image = render(cfg, [(truth[0], 0.0, 0.0)], extra=clutter, seed=5)
    found = detector.arena_points(image)
    assert len(found) == 1, found
    assert np.linalg.norm(found[0] - truth[0]) < 0.03
    assert len(detector.arena_points(np.full((HEIGHT, WIDTH), 128, np.uint8))) == 0
    assert len(detector.arena_points(render(cfg, [], seed=6))) == 0


def test_colour_input_and_drawing() -> None:
    cfg = make_config()
    detector = WhyConDetector.from_config(cfg)
    grey = render(cfg, [([0.3, -0.2, 0.5], 0.0, 0.0)])
    colour = cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR)
    assert np.allclose(detector.arena_points(colour), detector.arena_points(grey))
    packet = detector.detect(colour, capture_ts=10.0, now_ts=10.05)
    assert packet.points_arena.shape == (1, 3) and packet.capture_ts == 10.0 and packet.now_ts == 10.05
    assert detector.draw(colour).shape == colour.shape
    assert "<svg" in marker_svg() and 'r="61.00"' in marker_svg()


def test_pipeline_locks_ids_and_tracks_four_drones() -> None:
    starts = np.array([[-0.6, -0.3, 0.0], [-0.2, -0.3, 0.0], [0.2, -0.3, 0.0], [0.6, -0.3, 0.0]])
    cfg = make_config(4, starts.tolist())
    detector = WhyConDetector.from_config(cfg)
    pipe = LocalizationPipeline(cfg)
    dt = 1.0 / 30.0

    packet = detector.detect(render(cfg, [(p, 0.0, 0.0) for p in starts], seed=10), capture_ts=0.0, now_ts=0.03)
    ids = pipe.lock_ids(packet.points_arena, packet.capture_ts)
    assert all(np.linalg.norm(ids[i] - starts[i]) < 0.04 for i in range(4))

    worst = 0.0
    for k in range(1, 61):                         # 2 s: smooth climb with a sideways wave
        t = k * dt
        truth = starts.copy()
        truth[:, 2] = 0.5 * (1.0 - math.cos(math.pi * t / 2.0))        # smooth climb to 1 m
        truth[:, 1] += 0.15 * np.sin(2.0 * t + np.arange(4))
        packet = detector.detect(render(cfg, [(p, 0.0, 0.0) for p in truth], seed=100 + k),
                                 capture_ts=t, now_ts=t + 0.03)
        states = pipe.process_frame(packet.points_arena, packet.capture_ts, packet.now_ts)
        for i in range(4):
            assert states[i].status == "OK" and states[i].matched, (k, i, states[i])
            worst = max(worst, float(np.linalg.norm(states[i].position - truth[i])))
    assert worst < 0.06, worst


if __name__ == "__main__":
    import pytest

    raise SystemExit(pytest.main(["-q", __file__]))