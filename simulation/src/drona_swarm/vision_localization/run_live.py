"""Live WhyCon localisation: camera -> WhyConDetector -> LocalizationPipeline.

Fly-day sequence
    1. Check the camera delivers 30 fps at the configured size:
           python -m vision_localization.camera
    2. Solve the camera pose once. Lay four or more markers flat at measured Arena positions,
       nothing else in view, and pass those positions (any order):
           python -m vision_localization.run_live --calibrate "0,0,0;3,0,0;3,3,0;0,3,0"
       Copy the printed R and T into camera: in config.yaml.
    3. Put the drones on their launch pads (start_positions in config.yaml) and track:
           python -m vision_localization.run_live --show

Identities are bound on the pads: tracking starts only after exactly num_drones markers have
been seen close to the configured start positions. Press q in the window (or Ctrl+C) to stop.
A recorded video can replace the camera:  --source flight.mp4
"""

from __future__ import annotations

import argparse
import itertools
import sys
import time
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

if __package__ is None or __package__ == "":
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision_localization.calibration import _parse_cli_points, fit_rigid_transform_kabsch, format_extrinsics_yaml
from vision_localization.camera import CameraStream
from vision_localization.config import LocalizationConfig, load_config
from vision_localization.pipeline import LocalizationPipeline
from vision_localization.whycon import WhyConDetector

LOCK_STABLE_FRAMES = 10          # consecutive frames with exactly num_drones markers before locking


def check_resolution(cfg: LocalizationConfig, image: np.ndarray) -> None:
    height, width = image.shape[:2]
    if (width, height) != tuple(cfg.camera.resolution):
        raise SystemExit(
            f"Camera delivers {width}x{height} but camera.resolution is {list(cfg.camera.resolution)}. "
            "camera.K and dist_coeffs are only valid at the resolution they were calibrated for."
        )


def calibrate_extrinsics(cfg: LocalizationConfig, stream: CameraStream, arena_points: np.ndarray,
                         frames: int = 30) -> int:
    """Solve P_arena = R @ P_cam + T from unlabelled markers lying at known Arena positions."""
    count = len(arena_points)
    if count < 4:
        raise SystemExit("--calibrate needs at least four Arena points.")
    if count > 8:
        raise SystemExit("--calibrate supports at most eight points.")
    detector = WhyConDetector.from_config(cfg)
    samples: list[np.ndarray] = []
    deadline = time.time() + 30.0
    while len(samples) < frames and (stream.is_file or time.time() < deadline):
        frame = stream.read(timeout=1.0)
        if frame is None:
            break
        check_resolution(cfg, frame.image)
        points = detector.camera_points(frame.image)
        if len(points) != count:
            samples.clear()                       # demand an unbroken run of clean frames
            continue
        if samples:                               # keep the marker order of the first frame
            order = [int(np.argmin(np.linalg.norm(points - ref, axis=1))) for ref in samples[0]]
            if len(set(order)) != count:
                samples.clear()
                continue
            points = points[order]
        samples.append(points)
    if len(samples) < frames:
        raise SystemExit(f"Calibration failed: need {frames} consecutive frames showing exactly {count} markers.")
    camera_points = np.mean(samples, axis=0)
    # Detections are unlabelled: try every assignment and keep the one that fits rigidly.
    best = min((fit_rigid_transform_kabsch(camera_points[list(order)], arena_points)
                for order in itertools.permutations(range(count))), key=lambda fit: fit.rmse_m)
    print(format_extrinsics_yaml(best).strip())
    if best.rmse_m > 0.03:
        print(f"WARNING: fit error {best.rmse_m * 100:.1f} cm is large. Check the measured positions, "
              "whycon.outer_diameter_m and the intrinsic calibration.")
    return 0


def run(cfg: LocalizationConfig, stream: CameraStream, show: bool, max_frames: int, quiet: bool) -> int:
    detector = WhyConDetector.from_config(cfg)
    pipe = LocalizationPipeline(cfg)
    locked = False
    stable = 0
    frames = 0
    last_print = 0.0
    reason = "waiting for markers"
    while max_frames <= 0 or frames < max_frames:
        frame = stream.read(timeout=1.0)
        if frame is None:
            if stream.is_file:
                break
            print("No frame from the camera for 1 s.")
            continue
        if frames == 0:
            check_resolution(cfg, frame.image)
        frames += 1
        packet = detector.detect(frame.image, frame.capture_ts, frame.now_ts)
        labels: list[str] | None = None

        if not locked:
            stable = stable + 1 if len(packet.points_arena) == cfg.num_drones else 0
            reason = f"{len(packet.points_arena)}/{cfg.num_drones} markers visible"
            if stable >= LOCK_STABLE_FRAMES:
                try:
                    ids = pipe.lock_ids(packet.points_arena, packet.capture_ts)
                    locked = True
                    print("IDs locked on the launch pads:",
                          {i: np.round(p, 3).tolist() for i, p in sorted(ids.items())})
                except ValueError as exc:
                    stable = 0
                    reason = str(exc)
            states = {}
        else:
            states = pipe.process_frame(packet.points_arena, packet.capture_ts, packet.now_ts)
            if show and len(packet.points_arena):
                labels = []
                for point in packet.points_arena:
                    nearest = min(states.values(), key=lambda s: float(np.linalg.norm(s.position - point)))
                    labels.append(f"d{nearest.drone_id} ({point[0]:.2f}, {point[1]:.2f}, {point[2]:.2f})")

        if not quiet and frame.now_ts - last_print >= 0.5:
            last_print = frame.now_ts
            fps = stream.file_fps if stream.is_file else stream.measured_fps
            if not locked:
                print(f"[{fps:4.1f} fps] not locked: {reason}")
            else:
                print(f"[{fps:4.1f} fps] " + " | ".join(
                    f"d{i} {s.status:8s} ({s.position[0]:+.2f}, {s.position[1]:+.2f}, {s.position[2]:+.2f})"
                    for i, s in sorted(states.items())))
        if show:
            canvas = detector.draw(frame.image, labels)
            cv2.putText(canvas, "TRACKING" if locked else "NOT LOCKED: " + reason, (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow("vision_localization", canvas)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    if show:
        cv2.destroyAllWindows()
    print(f"Processed {frames} frame(s); IDs {'locked' if locked else 'never locked'}.")
    return 0 if locked else 1


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Live WhyCon localisation with a USB camera.")
    parser.add_argument("--config", type=str, default=None, help="Path to config.yaml.")
    parser.add_argument("--source", type=str, default=None, help="Camera index, device path or video file.")
    parser.add_argument("--show", action="store_true", help="Display the annotated camera image.")
    parser.add_argument("--frames", type=int, default=0, help="Stop after this many frames (0 = run until stopped).")
    parser.add_argument("--quiet", action="store_true", help="Do not print the state table.")
    parser.add_argument("--calibrate", type=str, default=None, metavar="'x,y,z;x,y,z;...'",
                        help="Solve camera R, T from markers lying at these Arena positions.")
    args = parser.parse_args(argv)
    cfg = load_config(args.config)
    stream = CameraStream(cfg.capture, source=args.source)
    try:
        stream.open()
        if args.calibrate:
            return calibrate_extrinsics(cfg, stream, _parse_cli_points(args.calibrate))
        return run(cfg, stream, args.show, args.frames, args.quiet)
    except KeyboardInterrupt:
        return 0
    finally:
        stream.close()


if __name__ == "__main__":
    raise SystemExit(main())