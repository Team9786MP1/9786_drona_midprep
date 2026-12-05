"""USB camera capture for the localisation pipeline (defaults suit a USB webcam such as the Lenovo FHD WC).

Three things matter for tracking drones with a USB webcam, and this module sets all of them:

  * MJPG pixel format. In the camera's default YUYV format USB 2.0 limits 720p to about
    10 fps; MJPG gives the full 30 fps.
  * Fixed focus. Autofocus moves the lens while drones fly, which changes the intrinsics
    the calibration (camera.K, dist_coeffs) was measured with.
  * Fresh frames with a capture time. A reader thread always keeps only the newest frame,
    so processing never works through a backlog, and every frame is stamped
    arrival time - capture.latency_s.

A video file can be used as `source` to replay a recording through the same code; its
frames are then delivered one by one in order, stamped frame_index / fps.

    python -m vision_localization.camera            # prints measured resolution and fps
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

from vision_localization.config import CaptureConfig, LocalizationConfig, load_config


@dataclass(frozen=True)
class Frame:
    """One camera frame with its timing."""

    image: np.ndarray        # BGR image as delivered by the camera (lens distortion not removed)
    capture_ts: float        # Estimated exposure time (s). Live: time.time() clock. File: index / fps
    now_ts: float            # Time the frame reached this process (s), same clock as capture_ts
    index: int               # Running frame number


class CameraStream:
    """Background reader that always hands out the newest frame."""

    def __init__(self, capture_cfg: CaptureConfig | None = None, source: str | None = None) -> None:
        self.cfg = capture_cfg if capture_cfg is not None else CaptureConfig()
        self.source = str(source if source is not None else self.cfg.source).strip()
        self.is_file = not self.source.lstrip("-").isdigit() and Path(self.source).is_file()
        self._capture: cv2.VideoCapture | None = None
        self._thread: threading.Thread | None = None
        self._condition = threading.Condition()
        self._latest: Frame | None = None
        self._delivered = -1
        self._running = False
        self._failed = False
        self._count = 0
        self._arrivals: list[float] = []
        self.file_fps = self.cfg.fps

    @classmethod
    def from_config(cls, cfg: LocalizationConfig | str | Path | None = None,
                    source: str | None = None) -> CameraStream:
        if not isinstance(cfg, LocalizationConfig):
            cfg = load_config(cfg)
        return cls(cfg.capture, source=source)

    # ----- life cycle -----
    def open(self) -> CameraStream:
        cfg = self.cfg
        if self.is_file:
            capture = cv2.VideoCapture(self.source)
        else:
            device: int | str = int(self.source) if self.source.lstrip("-").isdigit() else self.source
            backend = cfg.backend.lower()
            if backend == "auto":
                backend = "dshow" if sys.platform.startswith("win") else "v4l2" if sys.platform.startswith("linux") else ""
            api = {"v4l2": cv2.CAP_V4L2, "dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF}.get(backend, cv2.CAP_ANY)
            capture = cv2.VideoCapture(device, api)
            if not capture.isOpened() and api != cv2.CAP_ANY:
                capture = cv2.VideoCapture(device)
        if not capture.isOpened():
            raise RuntimeError(f"Cannot open camera or video source {self.source!r}.")
        self._capture = capture

        if self.is_file:
            fps = capture.get(cv2.CAP_PROP_FPS)
            self.file_fps = float(fps) if fps and fps > 0 else cfg.fps
            return self

        # Order matters on V4L2: pixel format first, then size, then rate.
        if cfg.fourcc:
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*cfg.fourcc))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
        capture.set(cv2.CAP_PROP_FPS, cfg.fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        capture.set(cv2.CAP_PROP_AUTOFOCUS, 1 if cfg.autofocus else 0)
        if not cfg.autofocus:
            capture.set(cv2.CAP_PROP_FOCUS, cfg.focus)
        if not cfg.auto_exposure:
            # V4L2 uses 1 = manual, 3 = auto; DirectShow uses 0.25 = manual, 0.75 = auto.
            capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1 if sys.platform.startswith("linux") else 0.25)
            capture.set(cv2.CAP_PROP_EXPOSURE, cfg.exposure)

        self._running = True
        self._thread = threading.Thread(target=self._reader, name="camera-reader", daemon=True)
        self._thread.start()
        return self

    def close(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._capture is not None:
            self._capture.release()
            self._capture = None

    def __enter__(self) -> CameraStream:
        return self.open()

    def __exit__(self, *_exc) -> None:
        self.close()

    # ----- frames -----
    def _reader(self) -> None:
        assert self._capture is not None
        failures = 0
        while self._running:
            ok = self._capture.grab()
            arrival = time.time()                  # stamp as early as possible, before decoding
            ok, image = self._capture.retrieve() if ok else (False, None)
            if not ok or image is None:
                failures += 1
                if failures >= 30:
                    with self._condition:
                        self._failed = True
                        self._condition.notify_all()
                    return
                time.sleep(0.01)
                continue
            failures = 0
            with self._condition:
                self._latest = Frame(image, arrival - self.cfg.latency_s, arrival, self._count)
                self._count += 1
                self._arrivals.append(arrival)
                del self._arrivals[:-60]
                self._condition.notify_all()

    def read(self, timeout: float = 1.0) -> Frame | None:
        """Next unseen frame, or None when none arrives in time (camera stalled or file ended)."""
        if self._capture is None:
            raise RuntimeError("CameraStream.read() called before open().")
        if self.is_file:
            ok, image = self._capture.read()
            if not ok or image is None:
                return None
            stamp = self._count / self.file_fps
            self._count += 1
            return Frame(image, stamp, stamp, self._count - 1)
        with self._condition:
            if not self._condition.wait_for(
                lambda: self._failed or (self._latest is not None and self._latest.index != self._delivered),
                timeout=timeout,
            ):
                return None
            if self._latest is None or self._latest.index == self._delivered:
                return None                         # reader stopped after repeated read failures
            self._delivered = self._latest.index
            # now_ts is refreshed so that it includes the time the frame waited to be picked up.
            return Frame(self._latest.image, self._latest.capture_ts, time.time(), self._latest.index)

    @property
    def measured_fps(self) -> float:
        """Frame rate actually delivered by the camera over the last frames (0 until known)."""
        with self._condition:
            if len(self._arrivals) < 2:
                return 0.0
            span = self._arrivals[-1] - self._arrivals[0]
            return (len(self._arrivals) - 1) / span if span > 0 else 0.0

    def frame_size(self) -> tuple[int, int]:
        """(width, height) the camera actually delivers."""
        if self._capture is None:
            raise RuntimeError("CameraStream is not open.")
        return (int(self._capture.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self._capture.get(cv2.CAP_PROP_FRAME_HEIGHT)))


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Open the camera and report what it actually delivers.")
    parser.add_argument("--config", type=str, default=None)
    parser.add_argument("--source", type=str, default=None, help="Override capture.source.")
    parser.add_argument("--seconds", type=float, default=5.0)
    args = parser.parse_args(argv)
    cfg = load_config(args.config)
    with CameraStream(cfg.capture, source=args.source) as stream:
        end = time.time() + args.seconds
        frames = 0
        while time.time() < end:
            frame = stream.read(timeout=1.0)
            if frame is None:
                break
            frames += 1
        size = stream.frame_size()
        print(f"source={stream.source!r} size={size[0]}x{size[1]} frames={frames} "
              f"fps={stream.measured_fps if not stream.is_file else stream.file_fps:.1f}")
        if size != (cfg.capture.width, cfg.capture.height):
            print(f"WARNING: asked for {cfg.capture.width}x{cfg.capture.height}; the camera refused that mode.")
        if size != tuple(cfg.camera.resolution):
            print(f"WARNING: camera.resolution in the config is {list(cfg.camera.resolution)}; "
                  "camera.K is only valid at the resolution it was calibrated for.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())