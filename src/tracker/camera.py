"""Asynchronous OpenCV webcam capture with atomic single-slot frame delivery."""

from __future__ import annotations

import threading
import time
from collections import deque
from contextlib import contextmanager
from typing import Iterator, Optional, Tuple

import cv2
import numpy as np

from tracker.config import CameraConfig


@contextmanager
def _suppress_opencv_logs() -> Iterator[None]:
    """Temporarily silence noisy OpenCV C++ backend warnings if supported."""
    logging_mod = getattr(getattr(cv2, "utils", None), "logging", None)
    if logging_mod is None:
        yield
        return
    prev_level = None
    try:
        prev_level = logging_mod.getLogLevel()
        silent = getattr(logging_mod, "LOG_LEVEL_SILENT", 0)
        logging_mod.setLogLevel(silent)
    except Exception:
        prev_level = None
    try:
        yield
    finally:
        if prev_level is not None:
            try:
                logging_mod.setLogLevel(prev_level)
            except Exception:
                pass


def _safe_set(cap: cv2.VideoCapture, prop_id: int, value: float) -> None:
    """Set a VideoCapture property without raising on picky camera drivers."""
    try:
        cap.set(prop_id, value)
    except Exception:
        pass


def list_cameras(max_index: int = 5) -> list[dict]:
    """Probe camera indices ``0..max_index-1`` with DirectShow and return working devices."""
    cameras: list[dict] = []
    with _suppress_opencv_logs():
        for idx in range(max(0, max_index)):
            cap: Optional[cv2.VideoCapture] = None
            try:
                cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
                if cap is not None and cap.isOpened():
                    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
                    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
                    cameras.append(
                        {
                            "index": idx,
                            "name": f"Camera {idx}",
                            "width": width,
                            "height": height,
                        }
                    )
            except Exception:
                continue
            finally:
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:
                        pass
    return cameras


class CameraCapture:
    """Dedicated daemon-thread webcam reader keeping only the latest frame."""

    def __init__(self, config: CameraConfig) -> None:
        self._config: CameraConfig = config.model_copy()
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._running: bool = False
        self._latest: Optional[Tuple[int, float, np.ndarray]] = None
        self._frame_id: int = 0
        self._frame_timestamps: deque[float] = deque(maxlen=35)
        self._props_dirty: bool = False
        self._reopen_needed: bool = False

    @property
    def is_running(self) -> bool:
        """Return True when the capture thread is active."""
        with self._lock:
            return (
                self._running
                and self._thread is not None
                and self._thread.is_alive()
            )

    @property
    def measured_fps(self) -> float:
        """Measured hardware webcam delivery FPS over recent frames."""
        with self._lock:
            if len(self._frame_timestamps) < 2:
                return 0.0
            span = self._frame_timestamps[-1] - self._frame_timestamps[0]
            if span <= 1e-6:
                return 0.0
            return (len(self._frame_timestamps) - 1) / span

    def start(self) -> None:
        """Start the background capture thread if not already running."""
        with self._lock:
            if self._running and self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._running = True
            self._props_dirty = False
            self._reopen_needed = False
            self._thread = threading.Thread(
                target=self._capture_loop,
                name="camera-capture",
                daemon=True,
            )
            self._thread.start()

    def stop(self) -> None:
        """Signal the capture thread to stop and wait for clean shutdown."""
        self._stop_event.set()
        with self._cond:
            self._cond.notify_all()
            thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
        with self._cond:
            self._running = False
            self._thread = None
            self._frame_timestamps.clear()
            self._cond.notify_all()

    def apply_config(self, config: CameraConfig) -> None:
        """Update capture parameters live; reopens device if device_index changed."""
        with self._lock:
            if config.device_index != self._config.device_index:
                self._reopen_needed = True
            else:
                self._props_dirty = True
            self._config = config.model_copy()

    def wait_for_frame(
        self, last_frame_id: int, timeout_s: float = 0.1
    ) -> Optional[Tuple[int, float, np.ndarray]]:
        """Block until a frame newer than ``last_frame_id`` arrives or timeout expires."""
        deadline = time.monotonic() + max(0.0, timeout_s)
        with self._cond:
            while not self._stop_event.is_set():
                if self._latest is not None and self._latest[0] != last_frame_id:
                    return self._latest
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._cond.wait(timeout=remaining)
            return None

    def get_latest(self) -> Optional[Tuple[int, float, np.ndarray]]:
        """Return the latest ``(frame_id, timestamp_s, frame_bgr)`` or ``None``."""
        with self._lock:
            return self._latest

    @staticmethod
    def _open_capture(device_index: int) -> Optional[cv2.VideoCapture]:
        """Open camera via DirectShow first, falling back to CAP_ANY."""
        with _suppress_opencv_logs():
            for backend in (cv2.CAP_DSHOW, cv2.CAP_ANY):
                cap: Optional[cv2.VideoCapture] = None
                try:
                    cap = cv2.VideoCapture(device_index, backend)
                    if cap is not None and cap.isOpened():
                        return cap
                except Exception:
                    pass
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:
                        pass
        return None

    @staticmethod
    def _apply_capture_props(cap: cv2.VideoCapture, cfg: CameraConfig) -> None:
        """Apply resolution, FPS, buffer size, MJPG, and exposure/gain safely."""
        try:
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")
            _safe_set(cap, cv2.CAP_PROP_FOURCC, float(fourcc))
        except Exception:
            pass
        _safe_set(cap, cv2.CAP_PROP_BUFFERSIZE, 1.0)
        _safe_set(cap, cv2.CAP_PROP_FRAME_WIDTH, float(cfg.width))
        _safe_set(cap, cv2.CAP_PROP_FRAME_HEIGHT, float(cfg.height))
        _safe_set(cap, cv2.CAP_PROP_FPS, float(cfg.fps))

        if cfg.auto_exposure:
            _safe_set(cap, cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)
        else:
            _safe_set(cap, cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
            _safe_set(cap, cv2.CAP_PROP_EXPOSURE, float(cfg.exposure))
            _safe_set(cap, cv2.CAP_PROP_GAIN, float(cfg.gain))

    def _capture_loop(self) -> None:
        cap: Optional[cv2.VideoCapture] = None
        try:
            with self._lock:
                cfg = self._config
                self._props_dirty = False
                self._reopen_needed = False

            cap = self._open_capture(cfg.device_index)
            if cap is not None:
                self._apply_capture_props(cap, cfg)

            while not self._stop_event.is_set():
                with self._lock:
                    cfg = self._config
                    reopen = self._reopen_needed
                    dirty = self._props_dirty
                    self._reopen_needed = False
                    self._props_dirty = False

                if reopen or cap is None or not cap.isOpened():
                    with self._lock:
                        self._frame_timestamps.clear()
                    if cap is not None:
                        try:
                            cap.release()
                        except Exception:
                            pass
                    cap = self._open_capture(cfg.device_index)
                    if cap is None:
                        self._stop_event.wait(0.1)
                        continue
                    self._apply_capture_props(cap, cfg)
                elif dirty:
                    self._apply_capture_props(cap, cfg)

                try:
                    ret, frame = cap.read()
                except Exception:
                    ret, frame = False, None

                if not ret or frame is None:
                    self._stop_event.wait(0.01)
                    continue

                if cfg.flip_horizontal:
                    frame = cv2.flip(frame, 1)

                ts = time.perf_counter()
                with self._cond:
                    self._frame_id += 1
                    self._latest = (self._frame_id, ts, frame)
                    self._frame_timestamps.append(ts)
                    self._cond.notify_all()
        finally:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
            with self._cond:
                self._running = False
                self._cond.notify_all()
