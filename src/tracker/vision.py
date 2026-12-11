"""MediaPipe FaceLandmarker integration, iris/EAR extraction, and debug overlay."""

from __future__ import annotations

import os
import shutil
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions
from mediapipe.tasks.python.vision import (
    FaceLandmarker,
    FaceLandmarkerOptions,
    RunningMode,
)

from tracker.fusion import TrackingFrameResult

MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "face_landmarker/face_landmarker/float16/1/face_landmarker.task"
)

# Landmark indices for roll-invariant iris tracking and Eye Aspect Ratio (EAR).
# Eye A (subject's right eye, left side of non-flipped image): outer=33, inner=133
_EYE_A = (33, 133, 159, 145, 468)
# Eye B (subject's left eye, right side of non-flipped image): inner=362, outer=263
_EYE_B = (362, 263, 386, 374, 473)
_EYE_CORNERS = (33, 133, 362, 263)
_IRIS_CENTERS = (468, 473)


def ensure_model_downloaded(model_dir: Path | str = "models") -> Path:
    """Ensure ``face_landmarker.task`` exists in ``model_dir``, downloading it if missing."""
    directory = Path(model_dir)
    directory.mkdir(parents=True, exist_ok=True)
    model_path = directory / "face_landmarker.task"
    if model_path.exists() and model_path.stat().st_size > 0:
        return model_path

    tmp_path = directory / "face_landmarker.task.tmp"
    try:
        with urllib.request.urlopen(MODEL_URL, timeout=60) as response, tmp_path.open("wb") as out_f:
            shutil.copyfileobj(response, out_f)
        os.replace(tmp_path, model_path)
    finally:
        if tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass
    return model_path


@dataclass
class VisionResult:
    """Per-frame 6DoF head pose matrix/translation, iris ratios, EAR, and landmarks."""

    face_detected: bool
    R: Optional[np.ndarray]
    t: Optional[np.ndarray]
    iris_rx: float
    iris_ry: float
    ear: float
    landmarks_norm: Optional[List[Tuple[float, float]]]


class FaceEyeLandmarker:
    """MediaPipe Tasks FaceLandmarker wrapper operating in VIDEO running mode."""

    def __init__(
        self,
        model_path: Optional[Path | str] = None,
        model_dir: Path | str = "models",
    ) -> None:
        resolved = Path(model_path) if model_path is not None else ensure_model_downloaded(model_dir)
        options = FaceLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=str(resolved)),
            running_mode=RunningMode.VIDEO,
            num_faces=1,
            output_facial_transformation_matrixes=True,
            output_face_blendshapes=False,
        )
        self._landmarker: Optional[FaceLandmarker] = FaceLandmarker.create_from_options(options)
        self._last_ts_ms: int = -1

    @staticmethod
    def _eye_metrics(
        pts_px: np.ndarray,
        left_idx: int,
        right_idx: int,
        upper_idx: int,
        lower_idx: int,
        iris_idx: int,
    ) -> Tuple[float, float, float]:
        """Compute roll-invariant normalized ``(dx, dy, ear)`` for one eye.

        ``left_idx`` and ``right_idx`` must be ordered left-to-right in image space
        so both eyes share consistent horizontal and vertical signs.
        """
        p_left = pts_px[left_idx]
        p_right = pts_px[right_idx]
        span = p_right - p_left
        norm = float(np.linalg.norm(span))
        if norm < 1e-6:
            return 0.0, 0.0, 0.0

        u_x = span / norm
        u_y = np.array([-u_x[1], u_x[0]], dtype=np.float64)
        center = 0.5 * (p_left + p_right)
        delta = pts_px[iris_idx] - center

        dx = float(np.dot(delta, u_x) / norm)
        dy = float(np.dot(delta, u_y) / norm)
        ear = float(np.linalg.norm(pts_px[upper_idx] - pts_px[lower_idx]) / norm)
        return dx, dy, ear

    def process_frame(self, frame_bgr: np.ndarray, timestamp_s: float) -> VisionResult:
        """Detect face landmarks, 4x4 pose matrix, normalized iris offset, and EAR."""
        if self._landmarker is None:
            raise RuntimeError("FaceEyeLandmarker has been closed")

        h, w = frame_bgr.shape[:2]
        rgb = np.ascontiguousarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        ts_ms = max(int(timestamp_s * 1000.0), self._last_ts_ms + 1)
        self._last_ts_ms = ts_ms

        result = self._landmarker.detect_for_video(mp_image, ts_ms)
        if not result.face_landmarks:
            return VisionResult(
                face_detected=False,
                R=None,
                t=None,
                iris_rx=0.0,
                iris_ry=0.0,
                ear=0.0,
                landmarks_norm=None,
            )

        face_lms = result.face_landmarks[0]
        landmarks_norm = [(float(lm.x), float(lm.y)) for lm in face_lms]

        R: Optional[np.ndarray] = None
        t: Optional[np.ndarray] = None
        if result.facial_transformation_matrixes:
            mat = np.asarray(result.facial_transformation_matrixes[0], dtype=np.float64)
            R = mat[:3, :3].copy()
            t = mat[:3, 3].copy()

        pts_px = np.array([(x * w, y * h) for x, y in landmarks_norm], dtype=np.float64)
        if len(pts_px) <= max(_EYE_A[4], _EYE_B[4]):
            return VisionResult(
                face_detected=True,
                R=R,
                t=t,
                iris_rx=0.0,
                iris_ry=0.0,
                ear=0.0,
                landmarks_norm=landmarks_norm,
            )

        # Eye A: outer(33) -> inner(133) is left-to-right in image.
        # Eye B: inner(362) -> outer(263) is left-to-right in image.
        dx_a, dy_a, ear_a = self._eye_metrics(pts_px, *_EYE_A)
        dx_b, dy_b, ear_b = self._eye_metrics(pts_px, *_EYE_B)

        return VisionResult(
            face_detected=True,
            R=R,
            t=t,
            iris_rx=0.5 * (dx_a + dx_b),
            iris_ry=0.5 * (dy_a + dy_b),
            ear=0.5 * (ear_a + ear_b),
            landmarks_norm=landmarks_norm,
        )

    def close(self) -> None:
        """Release underlying MediaPipe FaceLandmarker resources."""
        if self._landmarker is not None:
            try:
                self._landmarker.close()
            finally:
                self._landmarker = None


def draw_debug_overlay(
    frame_bgr: np.ndarray,
    vision_res: VisionResult,
    frame_res: TrackingFrameResult,
) -> np.ndarray:
    """Draw iris/eye-corner markers, calibration status, and yaw/pitch on a frame copy."""
    out = frame_bgr.copy()
    h, w = out.shape[:2]

    if vision_res.face_detected and vision_res.landmarks_norm:
        lms = vision_res.landmarks_norm
        num_lms = len(lms)
        for idx in _EYE_CORNERS:
            if idx < num_lms:
                px = (int(lms[idx][0] * w), int(lms[idx][1] * h))
                cv2.circle(out, px, 2, (0, 220, 0), -1, lineType=cv2.LINE_AA)

        iris_color = (0, 140, 255) if frame_res.blink_active else (0, 255, 255)
        for idx in _IRIS_CENTERS:
            if idx < num_lms:
                px = (int(lms[idx][0] * w), int(lms[idx][1] * h))
                cv2.circle(out, px, 4, iris_color, 1, lineType=cv2.LINE_AA)
                cv2.circle(out, px, 1, iris_color, -1, lineType=cv2.LINE_AA)

    state_label = frame_res.calibration_state.value.upper()
    if frame_res.calibration_progress < 1.0:
        status_text = f"{state_label} ({int(frame_res.calibration_progress * 100)}%)"
        status_color = (0, 200, 255)
    elif frame_res.face_detected:
        status_text = f"{state_label}"
        status_color = (80, 255, 120)
    else:
        status_text = f"{state_label} | NO FACE"
        status_color = (0, 100, 255)

    yaw_out = frame_res.final_output[3]
    pitch_out = frame_res.final_output[4]
    pose_text = f"Yaw: {yaw_out:+.1f}  Pitch: {pitch_out:+.1f}"

    font = cv2.FONT_HERSHEY_SIMPLEX
    for text, org, color in (
        (status_text, (12, 24), status_color),
        (pose_text, (12, 48), (240, 240, 240)),
    ):
        cv2.putText(out, text, org, font, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, org, font, 0.55, color, 1, cv2.LINE_AA)

    if frame_res.calibration_progress < 1.0:
        bar_w = max(80, min(220, w - 24))
        fill_w = int(bar_w * max(0.0, min(1.0, frame_res.calibration_progress)))
        cv2.rectangle(out, (12, 58), (12 + bar_w, 64), (40, 40, 40), -1)
        if fill_w > 0:
            cv2.rectangle(out, (12, 58), (12 + fill_w, 64), (0, 200, 255), -1)

    return out
