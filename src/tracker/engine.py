"""Real-time tracking engine coordinating camera, vision, fusion, outputs, and Web UI."""

from __future__ import annotations

import ctypes
import logging
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Deque, Dict, List, Literal, Optional, Tuple

import cv2
import numpy as np

from tracker.calibration import CalibrationState, has_extreme_gaze_gain
from tracker.camera import CameraCapture, list_cameras
from tracker.config import ProfileManager, TrackerConfig
from tracker.fusion import PoseFusionPipeline, TrackingFrameResult
from tracker.hotkeys import HotkeyListener, format_binding_label, play_feedback_tone
from tracker.interpolator import MotionInterpolator
from tracker.outputs import OutputDispatcher
from tracker.vision import FaceEyeLandmarker, draw_debug_overlay

logger = logging.getLogger(__name__)


def _elevate_process_priority() -> None:
    """Elevate process priority on Windows to avoid background throttling under fullscreen sims."""
    if sys.platform != "win32":
        return
    try:
        kernel32 = ctypes.windll.kernel32
        kernel32.GetCurrentProcess.restype = ctypes.c_void_p
        kernel32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        kernel32.SetPriorityClass.restype = ctypes.c_int
        handle = kernel32.GetCurrentProcess()
        if handle:
            kernel32.SetPriorityClass(handle, 0x00008000)  # ABOVE_NORMAL_PRIORITY_CLASS
    except Exception:
        pass


class _HighResPeriodicTimer:
    """Windows high-resolution waitable timer with winmm 1 ms fallback."""

    def __init__(self) -> None:
        self._handle: Optional[int] = None
        self._kernel32 = None
        self._winmm_active: bool = False

        if sys.platform != "win32":
            return

        try:
            kernel32 = ctypes.windll.kernel32
            kernel32.CreateWaitableTimerExW.argtypes = [
                ctypes.c_void_p,
                ctypes.c_wchar_p,
                ctypes.c_uint32,
                ctypes.c_uint32,
            ]
            kernel32.CreateWaitableTimerExW.restype = ctypes.c_void_p
            kernel32.SetWaitableTimer.argtypes = [
                ctypes.c_void_p,
                ctypes.POINTER(ctypes.c_longlong),
                ctypes.c_long,
                ctypes.c_void_p,
                ctypes.c_void_p,
                ctypes.c_int,
            ]
            kernel32.SetWaitableTimer.restype = ctypes.c_int
            kernel32.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
            kernel32.WaitForSingleObject.restype = ctypes.c_uint32
            kernel32.CloseHandle.argtypes = [ctypes.c_void_p]
            kernel32.CloseHandle.restype = ctypes.c_int

            handle = kernel32.CreateWaitableTimerExW(
                None, None, 0x00000002, 0x1F0003
            )
            if handle is not None and handle != 0:
                self._kernel32 = kernel32
                self._handle = handle
                return
        except Exception:
            self._handle = None
            self._kernel32 = None

        try:
            ctypes.windll.winmm.timeBeginPeriod(1)
            self._winmm_active = True
        except Exception:
            self._winmm_active = False

    def __enter__(self) -> "_HighResPeriodicTimer":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def sleep_until(self, remaining_s: float) -> None:
        """Sleep for approximately *remaining_s* seconds using the active timer backend."""
        if remaining_s <= 0.0:
            return
        if self._handle is not None and self._kernel32 is not None:
            try:
                due = ctypes.c_longlong(-max(1, int(remaining_s * 10_000_000)))
                ok = self._kernel32.SetWaitableTimer(
                    self._handle, ctypes.byref(due), 0, None, None, False
                )
                if ok:
                    self._kernel32.WaitForSingleObject(self._handle, 50)
                    return
            except Exception:
                pass
        time.sleep(remaining_s)

    def close(self) -> None:
        """Release timer handle or restore system timer resolution."""
        if self._handle is not None and self._kernel32 is not None:
            try:
                self._kernel32.CloseHandle(self._handle)
            except Exception:
                pass
            self._handle = None
            self._kernel32 = None
        if self._winmm_active:
            try:
                ctypes.windll.winmm.timeEndPeriod(1)
            except Exception:
                pass
            self._winmm_active = False


class TrackingEngine:
    """Thread-safe orchestrator for headless and hardware-backed 6DoF head+eye tracking."""

    def __init__(
        self,
        profiles_dir: Path | str = "profiles",
        model_dir: Path | str = "models",
        use_hardware: bool = True,
    ) -> None:
        self.profiles = ProfileManager(profiles_dir)
        self.config: TrackerConfig = self.profiles.load()
        self.model_dir = Path(model_dir)
        self.use_hardware = use_hardware

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._output_thread: Optional[threading.Thread] = None

        self.pipeline = PoseFusionPipeline(self.config)
        self.interpolator = MotionInterpolator(self.config.interpolation)
        self.outputs = OutputDispatcher(self.config.output)

        self.camera: Optional[CameraCapture] = None
        self.landmarker: Optional[FaceEyeLandmarker] = None
        self.hotkeys: Optional[HotkeyListener] = None

        self._paused: bool = False
        self._paused_flag: bool = False
        self._out_meta_lock = threading.Lock()
        self._output_times: Deque[float] = deque(maxlen=120)
        self._cam_dims: Tuple[int, int] = (
            self.config.camera.width,
            self.config.camera.height,
        )
        self._active_video_clients: int = 0
        self._active_ws_clients: int = 0

        self._latest_jpeg: Optional[bytes] = None
        self._latest_jpeg_ts: float = 0.0
        self._latest_iris: Tuple[float, float] = (0.0, 0.0)
        self._calib_5pt_samples: List[Tuple[float, float, float, float]] = []
        self._collecting_iris: Optional[List[Tuple[float, float]]] = None

        self._frame_times: Deque[float] = deque(maxlen=40)
        self._loop_latency_ms: float = 0.0
        self._latest_result = TrackingFrameResult(
            face_detected=False,
            blink_active=False,
            calibration_state=self.pipeline.calibration.state,
            calibration_progress=0.0,
            just_calibrated=False,
            raw_head_pose=(0.0,) * 6,
            filtered_head_pose=(0.0,) * 6,
            eye_gaze_deg=(0.0, 0.0),
            fused_pre_curve=(0.0,) * 6,
            final_output=(0.0,) * 6,
            iris_rel=(0.0, 0.0),
        )

    @property
    def active_video_clients(self) -> int:
        with self._lock:
            return self._active_video_clients

    def adjust_video_clients(self, delta: int) -> None:
        with self._lock:
            self._active_video_clients = max(0, self._active_video_clients + delta)
            if self._active_video_clients == 0:
                self._latest_jpeg = None

    @property
    def active_ws_clients(self) -> int:
        with self._lock:
            return self._active_ws_clients

    def adjust_ws_clients(self, delta: int) -> None:
        with self._lock:
            self._active_ws_clients = max(0, self._active_ws_clients + delta)

    def start(self) -> None:
        """Start hardware capture, vision, hotkeys, and the real-time tracking threads."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()

            if self.use_hardware:
                _elevate_process_priority()
                self.landmarker = FaceEyeLandmarker(model_dir=self.model_dir)
                self.camera = CameraCapture(self.config.camera)
                self.camera.start()
                self.hotkeys = HotkeyListener(
                    self.config.hotkeys,
                    on_recenter=self.recenter,
                    on_toggle_pause=self.toggle_pause,
                )
                self.hotkeys.start()
                self._thread = threading.Thread(
                    target=self._tracking_loop,
                    name="tracking-engine",
                    daemon=True,
                )
                self._thread.start()
                self._output_thread = threading.Thread(
                    target=self._output_loop,
                    name="output-240hz",
                    daemon=True,
                )
                self._output_thread.start()

    def stop(self) -> None:
        """Stop tracking and output threads, hotkeys, camera, landmarker, and output senders cleanly."""
        self._stop_event.set()
        with self._lock:
            thread = self._thread
            self._thread = None
            output_thread = self._output_thread
            self._output_thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
        if output_thread is not None and output_thread.is_alive():
            output_thread.join(timeout=2.0)

        if self.hotkeys is not None:
            self.hotkeys.stop()
            self.hotkeys = None
        if self.camera is not None:
            self.camera.stop()
            self.camera = None
        if self.landmarker is not None:
            self.landmarker.close()
            self.landmarker = None
        self.outputs.close()

    def _output_loop(self) -> None:
        """Emit interpolated 6DoF poses at the configured high-rate output cadence."""
        timer = _HighResPeriodicTimer()
        try:
            next_deadline = time.perf_counter()
            while not self._stop_event.is_set():
                rate = max(60, self.interpolator.target_rate_hz)
                period = 1.0 / rate
                next_deadline += period
                now = time.perf_counter()
                remaining = next_deadline - now
                if remaining > 0.0002:
                    timer.sleep_until(remaining)
                elif remaining < -2.0 * period:
                    next_deadline = now

                if self._stop_event.is_set():
                    break
                if self._paused_flag or self.interpolator.mode == "off":
                    continue

                tick_now = time.perf_counter()
                pose = self.interpolator.step(tick_now)
                cam_w, cam_h = self._cam_dims
                self.outputs.send_pose(pose, cam_width=cam_w, cam_height=cam_h)
                with self._out_meta_lock:
                    self._output_times.append(tick_now)
        finally:
            timer.close()

    def _tracking_loop(self) -> None:
        last_frame_id = -1
        while not self._stop_event.is_set():
            cam = self.camera
            lm = self.landmarker
            if cam is None or lm is None:
                self._stop_event.wait(0.05)
                continue

            frame_pkt = cam.wait_for_frame(last_frame_id, timeout_s=0.1)
            if frame_pkt is None:
                continue
            frame_id, ts_s, frame_bgr = frame_pkt
            last_frame_id = frame_id

            t0 = time.perf_counter()
            try:
                vision_res = lm.process_frame(frame_bgr, ts_s)
            except Exception:
                logger.exception("Error during FaceEyeLandmarker frame processing")
                continue

            with self._lock:
                paused = self._paused
                audio_beep = self.config.calibration.audio_beep
                cam_w = self.config.camera.width
                cam_h = self.config.camera.height
                video_clients = self._active_video_clients

                if vision_res.face_detected:
                    self._latest_iris = (vision_res.iris_rx, vision_res.iris_ry)
                    if self._collecting_iris is not None:
                        self._collecting_iris.append((vision_res.iris_rx, vision_res.iris_ry))

                if not paused:
                    res = self.pipeline.process(
                        face_detected=vision_res.face_detected,
                        R=vision_res.R,
                        t=vision_res.t,
                        iris_rx=vision_res.iris_rx,
                        iris_ry=vision_res.iris_ry,
                        ear=vision_res.ear,
                        timestamp_s=ts_s,
                    )
                    self._latest_result = res
                    now_arr = time.perf_counter()
                    if res.just_calibrated:
                        self.interpolator.reset(res.final_output)
                    else:
                        self.interpolator.push_target(
                            res.final_output, sample_ts=ts_s, arrival_ts=now_arr
                        )
                    if self.config.interpolation.mode == "off":
                        self.outputs.send_pose(
                            res.final_output, cam_width=cam_w, cam_height=cam_h
                        )
                        with self._out_meta_lock:
                            self._output_times.append(now_arr)
                    if res.just_calibrated:
                        play_feedback_tone("calibrated", enabled=audio_beep)
                else:
                    res = self._latest_result

                now = time.perf_counter()
                self._frame_times.append(now)
                self._loop_latency_ms = (now - t0) * 1000.0

                should_encode_jpeg = video_clients > 0 and (now - self._latest_jpeg_ts) >= (1.0 / 25.0)

            if should_encode_jpeg:
                try:
                    annotated = draw_debug_overlay(frame_bgr, vision_res, res)
                    ok, buf = cv2.imencode(
                        ".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 75]
                    )
                    if ok:
                        with self._lock:
                            if self._active_video_clients > 0:
                                self._latest_jpeg = buf.tobytes()
                                self._latest_jpeg_ts = now
                except Exception:
                    logger.exception("Error encoding MJPEG preview frame")

    def get_latest_jpeg(self) -> Optional[bytes]:
        """Return latest encoded MJPEG frame if preview clients are active."""
        with self._lock:
            return self._latest_jpeg

    def _compute_fps_locked(self) -> float:
        if len(self._frame_times) < 2:
            return 0.0
        span = self._frame_times[-1] - self._frame_times[0]
        if span <= 1e-6:
            return 0.0
        return (len(self._frame_times) - 1) / span

    def _compute_output_hz(self) -> float:
        with self._out_meta_lock:
            if len(self._output_times) < 2:
                return 0.0
            last = self._output_times[-1]
            if (time.perf_counter() - last) > 0.5:
                return 0.0
            span = last - self._output_times[0]
            if span <= 1e-6:
                return 0.0
            return (len(self._output_times) - 1) / span

    def get_telemetry(self) -> Dict[str, object]:
        """Return lock-free-compatible telemetry snapshot for UI and WebSocket."""
        with self._lock:
            tracking_fps = round(self._compute_fps_locked(), 1)
            cam_fps = (
                round(self.camera.measured_fps, 1)
                if self.camera is not None
                else tracking_fps
            )
            out_hz = self._compute_output_hz()
            payload = self._latest_result.to_telemetry_dict()
            payload.update(
                {
                    "fps": tracking_fps,
                    "camera_fps": cam_fps,
                    "output_hz": round(out_hz, 1),
                    "interpolation_mode": self.config.interpolation.mode,
                    "low_fps_auto_exposure_warn": bool(
                        self.config.camera.auto_exposure and 0.0 < cam_fps < 45.0
                    ),
                    "gaze_high_gain_warn": has_extreme_gaze_gain(self.config.calibration),
                    "loop_latency_ms": round(self._loop_latency_ms, 2),
                    "paused": self._paused,
                    "active_video_clients": self._active_video_clients,
                    "active_ws_clients": self._active_ws_clients,
                    "gaze_calibrated": self.config.calibration.gaze_matrix is not None,
                    "calib_5pt_count": len(self._calib_5pt_samples),
                }
            )
            return payload

    def get_status(self) -> Dict[str, object]:
        """Return full status including telemetry, config, profiles, and hotkey labels."""
        with self._lock:
            return {
                "telemetry": self.get_telemetry(),
                "config": self.config.model_dump(),
                "active_profile": self.profiles.active_name,
                "profiles": self.profiles.list_profiles(),
                "hotkey_labels": {
                    "recenter": format_binding_label(self.config.hotkeys.recenter_binding),
                    "pause": format_binding_label(self.config.hotkeys.pause_binding),
                },
                "use_hardware": self.use_hardware,
            }

    def update_config(self, new_config: TrackerConfig) -> Dict[str, object]:
        """Apply updated configuration live across all subsystems and persist active profile."""
        with self._lock:
            cam_changed = new_config.camera != self.config.camera
            self.config = new_config.model_copy(deep=True)
            self.pipeline.apply_config(self.config)
            self.outputs.apply_config(self.config.output)
            self.interpolator.configure(self.config.interpolation)
            self._cam_dims = (self.config.camera.width, self.config.camera.height)
            if self.camera is not None and cam_changed:
                self.camera.apply_config(self.config.camera)
            if self.hotkeys is not None:
                self.hotkeys.apply_config(self.config.hotkeys)
            cfg_to_save = self.config.model_copy(deep=True)
            status = self.get_status()
        self.profiles.save(cfg_to_save)
        return status

    def apply_preset(
        self, preset_name: Literal["gt_stable", "formula_fast", "truck_wide"]
    ) -> Dict[str, object]:
        """Apply a named filter preset and persist."""
        with self._lock:
            updated = self.config.model_copy(deep=True)
            updated.apply_preset(preset_name)
            return self.update_config(updated)

    def recenter(self) -> bool:
        """Instantly recenter cockpit view to current pose."""
        with self._lock:
            ok = self.pipeline.recenter_now()
            audio_beep = self.config.calibration.audio_beep
            if ok:
                # Immediately reflect calibrated state in snapshot even while paused/headless
                self._latest_result.calibration_state = CalibrationState.CALIBRATED
                self._latest_result.calibration_progress = 1.0
                self.interpolator.reset((0.0,) * 6)
        if ok:
            play_feedback_tone("recenter", enabled=audio_beep)
        return ok

    def start_autocalibrate(self) -> None:
        """Restart the 1.5s startup auto-calibration window."""
        with self._lock:
            self.pipeline.start_auto_calibration()
            self._latest_result.calibration_state = CalibrationState.AUTO_CALIBRATING
            self._latest_result.calibration_progress = 0.0

    def toggle_pause(self) -> bool:
        """Toggle pause state and return new paused boolean."""
        with self._lock:
            was_paused = self._paused
            self._paused = not self._paused
            paused = self._paused
            self._paused_flag = paused
            audio_beep = self.config.calibration.audio_beep
        if was_paused and not paused:
            self.interpolator.notify_unpaused(time.perf_counter())
        play_feedback_tone("pause", enabled=audio_beep)
        return paused

    def list_available_cameras(self) -> List[dict]:
        """Enumerate DirectShow cameras (returns empty list in headless test mode)."""
        if not self.use_hardware:
            return []
        return list_cameras()

    def reset_5point_calibration(self) -> Dict[str, object]:
        """Clear saved 5-point gaze matrix and pending samples."""
        with self._lock:
            self._calib_5pt_samples.clear()
            updated = self.config.model_copy(deep=True)
            updated.calibration.gaze_matrix = None
            return self.update_config(updated)

    def sample_5point_target(
        self,
        target_yaw_deg: float,
        target_pitch_deg: float,
        duration_s: float = 0.5,
    ) -> Dict[str, object]:
        """Collect iris samples while user fixates on a calibration target."""
        if self.use_hardware:
            with self._lock:
                self._collecting_iris = []
            time.sleep(max(0.15, min(2.0, duration_s)))
            with self._lock:
                samples = list(self._collecting_iris or [])
                self._collecting_iris = None
                fallback = self._latest_iris
        else:
            with self._lock:
                samples = [self._latest_iris]
                fallback = self._latest_iris

        if samples:
            med_rx = float(np.median([s[0] for s in samples]))
            med_ry = float(np.median([s[1] for s in samples]))
        else:
            med_rx, med_ry = fallback

        with self._lock:
            self._calib_5pt_samples.append(
                (med_rx, med_ry, float(target_yaw_deg), float(target_pitch_deg))
            )
            count = len(self._calib_5pt_samples)

        return {
            "sample_count": count,
            "iris_rx": round(med_rx, 5),
            "iris_ry": round(med_ry, 5),
            "target_yaw_deg": float(target_yaw_deg),
            "target_pitch_deg": float(target_pitch_deg),
        }

    def finish_5point_calibration(self) -> List[List[float]]:
        """Fit 2x3 gaze matrix from collected samples, persist, and play confirmation tone."""
        with self._lock:
            samples = list(self._calib_5pt_samples)
            if len(samples) < 3:
                raise ValueError("At least 3 calibration points must be sampled before finishing")
            matrix = self.pipeline.calibration.fit_5point_gaze(samples)
            self._calib_5pt_samples.clear()
            updated = self.config.model_copy(deep=True)
            updated.calibration.gaze_matrix = matrix
            audio_beep = updated.calibration.audio_beep
            self.update_config(updated)
        play_feedback_tone("calibrated", enabled=audio_beep)
        return matrix

    def learn_hotkey(self, action: Literal["recenter", "pause"], timeout_s: float = 5.0) -> Optional[Dict[str, str]]:
        """Wait up to timeout_s for a keyboard/wheel button press and bind it to action."""
        if not self.use_hardware or self.hotkeys is None:
            return None
        captured = self.hotkeys.learn_next_binding(timeout_s=timeout_s)
        if captured is None:
            return None
        with self._lock:
            updated = self.config.model_copy(deep=True)
            if action == "recenter":
                updated.hotkeys.recenter_binding = captured["binding"]
            else:
                updated.hotkeys.pause_binding = captured["binding"]
            self.update_config(updated)
        return captured

    def switch_profile(self, name: str) -> Dict[str, object]:
        """Load an existing profile and apply it live."""
        with self._lock:
            cfg = self.profiles.load(name)
            self.interpolator.reset((0.0,) * 6)
            return self.update_config(cfg)

    def save_profile_as(self, name: str) -> Dict[str, object]:
        """Save current configuration under a new or existing profile name."""
        with self._lock:
            self.profiles.save(self.config, name=name)
            return self.get_status()

    def delete_profile(self, name: str) -> Dict[str, object]:
        """Delete a non-default profile and reload active profile if changed."""
        with self._lock:
            self.profiles.delete(name)
            cfg = self.profiles.load(self.profiles.active_name)
            return self.update_config(cfg)

    def feed_synthetic_pose(
        self,
        face_detected: bool,
        R: Optional[np.ndarray],
        t: Optional[np.ndarray],
        iris_rx: float,
        iris_ry: float,
        ear: float,
        timestamp_s: float,
    ) -> TrackingFrameResult:
        """Deterministic helper for unit/API testing without physical webcam hardware."""
        with self._lock:
            self._latest_iris = (iris_rx, iris_ry)
            res = self.pipeline.process(face_detected, R, t, iris_rx, iris_ry, ear, timestamp_s)
            self._latest_result = res
            self.interpolator.push_target(
                res.final_output, sample_ts=timestamp_s, arrival_ts=timestamp_s
            )
            return res
