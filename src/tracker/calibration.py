"""Calibration manager: 1.5s startup auto-zero, 3D offset decoupling, and 5-point gaze regression."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Deque, List, Optional, Tuple

import numpy as np

from tracker.config import CalibrationConfig


class CalibrationState(str, Enum):
    """Lifecycle states of neutral head/eye calibration."""

    UNCALIBRATED = "UNCALIBRATED"
    AUTO_CALIBRATING = "AUTO_CALIBRATING"
    CALIBRATED = "CALIBRATED"


@dataclass
class _StartupSample:
    timestamp_s: float
    R: np.ndarray
    t: np.ndarray
    rx: float
    ry: float
    ear: float


def rotation_matrix_to_euler_deg(R: np.ndarray) -> Tuple[float, float, float]:
    """
    Extract (yaw_deg, pitch_deg, roll_deg) from a 3x3 rotation matrix.

    Coordinate convention (OpenCV / MediaPipe facial transformation matrix in camera space):
      +X: right in camera image (or mirrored), +Y: up, +Z: toward camera.
      Yaw   = rotation around Y axis (looking left/right)
      Pitch = rotation around X axis (looking up/down)
      Roll  = rotation around Z axis (head tilt)
    """
    sy = math.sqrt(float(R[0, 0] * R[0, 0] + R[2, 0] * R[2, 0]))
    singular = sy < 1e-6

    if not singular:
        yaw = math.atan2(-float(R[2, 0]), sy)
        pitch = math.atan2(float(R[2, 1]), float(R[2, 2]))
        roll = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        yaw = math.atan2(-float(R[2, 0]), sy)
        pitch = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        roll = 0.0

    # Handle alternate decomposition cleanly when R[2,0] is near +-1 or normal range:
    # Using standard Y-X-Z intrinsic Tait-Bryan angles:
    # R = Ry(yaw) @ Rx(pitch) @ Rz(roll)
    # R[1, 2] = -sin(pitch)  -> pitch = arcsin(-R[1, 2])
    sin_pitch = max(-1.0, min(1.0, -float(R[1, 2])))
    pitch = math.asin(sin_pitch)
    if abs(math.cos(pitch)) > 1e-5:
        yaw = math.atan2(float(R[0, 2]), float(R[2, 2]))
        roll = math.atan2(float(R[1, 0]), float(R[1, 1]))
    else:
        yaw = math.atan2(-float(R[2, 0]), float(R[0, 0]))
        roll = 0.0

    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def euler_deg_to_rotation_matrix(yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> np.ndarray:
    """Build Y-X-Z rotation matrix matching rotation_matrix_to_euler_deg."""
    y = math.radians(yaw_deg)
    p = math.radians(pitch_deg)
    r = math.radians(roll_deg)

    cy, sy = math.cos(y), math.sin(y)
    cp, sp = math.cos(p), math.sin(p)
    cr, sr = math.cos(r), math.sin(r)

    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float64)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cp, -sp], [0.0, sp, cp]], dtype=np.float64)
    Rz = np.array([[cr, -sr, 0.0], [sr, cr, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Ry @ Rx @ Rz


def orthogonalize_rotation(M: np.ndarray) -> np.ndarray:
    """Project an averaged 3x3 matrix onto SO(3) via SVD."""
    U, _, Vt = np.linalg.svd(M)
    d = float(np.linalg.det(U @ Vt))
    diag = np.diag([1.0, 1.0, 1.0 if d >= 0.0 else -1.0])
    return U @ diag @ Vt


def has_extreme_gaze_gain(config: CalibrationConfig, limit: float = 450.0) -> bool:
    """Return True if a stored 2x3 gaze matrix has linear gains exceeding limit."""
    if config.gaze_matrix is None:
        return False
    try:
        matrix = np.asarray(config.gaze_matrix, dtype=np.float64)
    except (TypeError, ValueError):
        return False
    if matrix.shape != (2, 3):
        return False
    return any(abs(float(row[1])) > limit or abs(float(row[2])) > limit for row in matrix)


class CalibrationManager:
    """Handles startup auto-calibration, cross-axis camera offset decoupling, and 5-point gaze fit."""

    def __init__(self, config: CalibrationConfig) -> None:
        self.config = config
        self.state: CalibrationState = (
            CalibrationState.AUTO_CALIBRATING
            if config.auto_calibrate_on_startup
            else CalibrationState.UNCALIBRATED
        )
        self.R_0: np.ndarray = np.eye(3, dtype=np.float64)
        self.t_0: np.ndarray = np.zeros(3, dtype=np.float64)
        self.iris_0: Tuple[float, float] = (0.0, 0.0)
        self.ear_0: float = 0.28
        self.progress: float = 0.0
        self._samples: Deque[_StartupSample] = deque()

    def update_config(self, config: CalibrationConfig) -> None:
        """Update calibration settings."""
        self.config = config

    def start_auto_calibration(self) -> None:
        """Enter startup auto-calibration window and clear prior samples."""
        self._samples.clear()
        self.progress = 0.0
        self.state = CalibrationState.AUTO_CALIBRATING

    def instant_recenter(
        self,
        R: np.ndarray,
        t: np.ndarray,
        iris_rx: float,
        iris_ry: float,
        ear: float,
    ) -> None:
        """Immediately latch current pose as neutral cockpit center."""
        self.R_0 = orthogonalize_rotation(np.asarray(R, dtype=np.float64))
        self.t_0 = np.asarray(t, dtype=np.float64).copy()
        self.iris_0 = (float(iris_rx), float(iris_ry))
        if ear > 0.08:
            self.ear_0 = float(ear)
        self._samples.clear()
        self.progress = 1.0
        self.state = CalibrationState.CALIBRATED

    def feed_startup_sample(
        self,
        R: np.ndarray,
        t: np.ndarray,
        iris_rx: float,
        iris_ry: float,
        ear: float,
        timestamp_s: float,
    ) -> bool:
        """
        Feed one frame during AUTO_CALIBRATING.

        Returns True on the exact frame that completes calibration cleanly.
        """
        if self.state != CalibrationState.AUTO_CALIBRATING:
            return False

        sample = _StartupSample(
            timestamp_s=timestamp_s,
            R=np.asarray(R, dtype=np.float64).copy(),
            t=np.asarray(t, dtype=np.float64).copy(),
            rx=float(iris_rx),
            ry=float(iris_ry),
            ear=float(ear),
        )
        self._samples.append(sample)

        duration = self.config.startup_duration_s
        while self._samples and (timestamp_s - self._samples[0].timestamp_s) > duration * 1.25:
            self._samples.popleft()

        if len(self._samples) < 2:
            self.progress = 0.0
            return False

        span = self._samples[-1].timestamp_s - self._samples[0].timestamp_s
        self.progress = max(0.0, min(1.0, span / duration))

        if span < duration or len(self._samples) < 15:
            return False

        eulers = np.array([rotation_matrix_to_euler_deg(s.R) for s in self._samples], dtype=np.float64)
        ts = np.array([s.t for s in self._samples], dtype=np.float64)

        ang_std = float(np.max(np.std(eulers, axis=0)))
        pos_std = float(np.max(np.std(ts, axis=0)))
        if ang_std > self.config.stability_deg_threshold or pos_std > self.config.stability_cm_threshold:
            # Keep newest half of buffer while user settles still
            while len(self._samples) > 10:
                self._samples.popleft()
            self.progress = 0.25
            return False

        mean_R = np.mean(np.array([s.R for s in self._samples], dtype=np.float64), axis=0)
        self.R_0 = orthogonalize_rotation(mean_R)
        self.t_0 = np.median(ts, axis=0)
        self.iris_0 = (
            float(np.median([s.rx for s in self._samples])),
            float(np.median([s.ry for s in self._samples])),
        )
        valid_ears = [s.ear for s in self._samples if s.ear > 0.08]
        if valid_ears:
            self.ear_0 = float(np.median(valid_ears))

        self._samples.clear()
        self.progress = 1.0
        self.state = CalibrationState.CALIBRATED
        return True

    def compute_relative_head_pose(
        self,
        R: np.ndarray,
        t: np.ndarray,
    ) -> Tuple[float, float, float, float, float, float]:
        """
        Compute decoupled 6DoF head pose relative to calibrated neutral center.

        Uses R_rel = R_offset @ R_0.T @ R so tilted/angled webcam mounting does not
        create parasitic Roll when turning Yaw.
        """
        R_curr = np.asarray(R, dtype=np.float64)
        t_curr = np.asarray(t, dtype=np.float64)

        R_offset = euler_deg_to_rotation_matrix(
            self.config.camera_yaw_offset_deg,
            self.config.camera_pitch_offset_deg,
            0.0,
        )
        R_basis = R_offset @ self.R_0.T
        R_rel = R_basis @ R_curr
        t_rel = R_basis @ (t_curr - self.t_0)

        yaw_deg, pitch_deg, roll_deg = rotation_matrix_to_euler_deg(R_rel)
        return (
            float(t_rel[0]),
            float(t_rel[1]),
            float(t_rel[2]),
            yaw_deg,
            pitch_deg,
            roll_deg,
        )

    def map_iris_to_degrees(self, iris_rx: float, iris_ry: float) -> Tuple[float, float]:
        """Map relative iris offset (dx, dy) to gaze (yaw_deg, pitch_deg)."""
        dx = float(iris_rx - self.iris_0[0])
        dy = float(iris_ry - self.iris_0[1])

        if self.config.gaze_matrix is not None:
            M = np.asarray(self.config.gaze_matrix, dtype=np.float64)
            if M.shape == (2, 3):
                vec = np.array([1.0, dx, dy], dtype=np.float64)
                out = M @ vec
                return float(out[0]), float(out[1])

        return (
            dx * self.config.default_eye_gain_yaw,
            dy * self.config.default_eye_gain_pitch,
        )

    def fit_5point_gaze(
        self,
        samples: List[Tuple[float, float, float, float]],
        ridge_lambda: float = 1e-3,
    ) -> List[List[float]]:
        """
        Fit 2x3 affine matrix mapping [1, dx, dy] -> [target_yaw_deg, target_pitch_deg].

        Each sample is (iris_rx, iris_ry, target_yaw_deg, target_pitch_deg).
        """
        if len(samples) < 3:
            raise ValueError("At least 3 calibration points are required for gaze fit")

        rows_X: List[List[float]] = []
        rows_Y: List[List[float]] = []
        for rx, ry, tyaw, tpitch in samples:
            dx = float(rx - self.iris_0[0])
            dy = float(ry - self.iris_0[1])
            rows_X.append([1.0, dx, dy])
            rows_Y.append([float(tyaw), float(tpitch)])

        X = np.asarray(rows_X, dtype=np.float64)
        Y = np.asarray(rows_Y, dtype=np.float64)

        sx = max(float(np.std(X[:, 1])), 0.015)
        sy = max(float(np.std(X[:, 2])), 0.012)
        Xs = np.column_stack([np.ones(len(X), dtype=np.float64), X[:, 1] / sx, X[:, 2] / sy])

        reg = np.diag([1e-8, ridge_lambda, ridge_lambda])
        W = np.linalg.solve(Xs.T @ Xs + reg, Xs.T @ Y)  # shape (3, 2)
        W[1, :] /= sx
        W[2, :] /= sy

        matrix = W.T  # shape (2, 3)
        matrix[:, 1:] = np.clip(matrix[:, 1:], -450.0, 450.0)
        return [[round(float(v), 6) for v in row] for row in matrix]
