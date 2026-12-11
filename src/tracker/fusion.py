"""Real-time 6DoF Head + 2DoF Eye Fusion Pipeline."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from tracker.calibration import CalibrationManager, CalibrationState
from tracker.config import TrackerConfig
from tracker.filters import AxisResponseCurve, BlinkGate, FaceLossSmoother, OneEuroFilter, soft_deadzone

AXES = ("x", "y", "z", "yaw", "pitch", "roll")


@dataclass
class TrackingFrameResult:
    """Full per-frame snapshot produced by PoseFusionPipeline."""

    face_detected: bool
    blink_active: bool
    calibration_state: CalibrationState
    calibration_progress: float
    just_calibrated: bool
    raw_head_pose: Tuple[float, float, float, float, float, float]
    filtered_head_pose: Tuple[float, float, float, float, float, float]
    eye_gaze_deg: Tuple[float, float]
    fused_pre_curve: Tuple[float, float, float, float, float, float]
    final_output: Tuple[float, float, float, float, float, float]
    iris_rel: Tuple[float, float]

    def to_telemetry_dict(self) -> Dict[str, object]:
        """Serialize snapshot cleanly for WebSocket telemetry."""
        return {
            "face_detected": self.face_detected,
            "blink_active": self.blink_active,
            "calibration_state": self.calibration_state.value,
            "calibration_progress": round(self.calibration_progress, 3),
            "raw_head": dict(zip(AXES, (round(v, 2) for v in self.raw_head_pose))),
            "eye_gaze": {
                "yaw": round(self.eye_gaze_deg[0], 2),
                "pitch": round(self.eye_gaze_deg[1], 2),
            },
            "fused_input": dict(zip(AXES, (round(v, 2) for v in self.fused_pre_curve))),
            "output": dict(zip(AXES, (round(v, 2) for v in self.final_output))),
        }


class PoseFusionPipeline:
    """Combines CalibrationManager, BlinkGate, OneEuroFilters, and 6-axis curves."""

    def __init__(self, config: TrackerConfig) -> None:
        self.config = config
        self.calibration = CalibrationManager(config.calibration)
        self.blink_gate = BlinkGate(
            ratio_threshold=config.filters.blink_ear_ratio_threshold,
            hold_ms=config.filters.blink_hold_ms,
        )
        self.face_loss = FaceLossSmoother(config.filters.face_loss_return_s)
        self._head_filters = [
            OneEuroFilter(
                min_cutoff=config.filters.head_min_cutoff,
                beta=config.filters.head_beta,
                d_cutoff=config.filters.head_d_cutoff,
            )
            for _ in range(6)
        ]
        self._eye_filters = [
            OneEuroFilter(
                min_cutoff=config.filters.eye_min_cutoff,
                beta=config.filters.eye_beta,
                d_cutoff=1.0,
            )
            for _ in range(2)
        ]
        self._last_raw_R: Optional[np.ndarray] = None
        self._last_raw_t: Optional[np.ndarray] = None
        self._last_iris: Tuple[float, float] = (0.0, 0.0)
        self._last_ear: float = 0.28

    def apply_config(self, config: TrackerConfig) -> None:
        """Apply updated config live without resetting active calibration."""
        self.config = config
        self.calibration.update_config(config.calibration)
        self.blink_gate.configure(
            ratio_threshold=config.filters.blink_ear_ratio_threshold,
            hold_ms=config.filters.blink_hold_ms,
        )
        self.face_loss.configure(config.filters.face_loss_return_s)
        for f in self._head_filters:
            f.configure(
                min_cutoff=config.filters.head_min_cutoff,
                beta=config.filters.head_beta,
                d_cutoff=config.filters.head_d_cutoff,
            )
        for f in self._eye_filters:
            f.configure(
                min_cutoff=config.filters.eye_min_cutoff,
                beta=config.filters.eye_beta,
                d_cutoff=1.0,
            )

    def recenter_now(self) -> bool:
        """Instantly recenter using last detected pose and reset smoothing tails."""
        if self._last_raw_R is None or self._last_raw_t is None:
            return False
        self.calibration.instant_recenter(
            self._last_raw_R,
            self._last_raw_t,
            self._last_iris[0],
            self._last_iris[1],
            self._last_ear,
        )
        self.blink_gate.set_baseline(self.calibration.ear_0)
        self.blink_gate.reset()
        for f in self._head_filters:
            f.reset()
        for f in self._eye_filters:
            f.reset()
        return True

    def start_auto_calibration(self) -> None:
        """Restart startup 1.5s auto-calibration sequence."""
        self.calibration.start_auto_calibration()

    @staticmethod
    def _radial_eye_deadzone(yaw_deg: float, pitch_deg: float, deadzone_deg: float) -> Tuple[float, float]:
        if deadzone_deg <= 0.0:
            return yaw_deg, pitch_deg
        mag = math.hypot(yaw_deg, pitch_deg)
        if mag <= deadzone_deg or mag < 1e-8:
            return 0.0, 0.0
        eff = soft_deadzone(mag, deadzone_deg)
        scale = eff / mag
        return yaw_deg * scale, pitch_deg * scale

    def process(
        self,
        face_detected: bool,
        R: Optional[np.ndarray],
        t: Optional[np.ndarray],
        iris_rx: float,
        iris_ry: float,
        ear: float,
        timestamp_s: float,
    ) -> TrackingFrameResult:
        """Run one tracking step and return all intermediate and final 6DoF values."""
        just_calibrated = False
        if face_detected and R is not None and t is not None:
            self._last_raw_R = R
            self._last_raw_t = t
            self._last_iris = (iris_rx, iris_ry)
            self._last_ear = ear

            if self.calibration.state == CalibrationState.AUTO_CALIBRATING:
                just_calibrated = self.calibration.feed_startup_sample(
                    R, t, iris_rx, iris_ry, ear, timestamp_s
                )
                if just_calibrated:
                    self.blink_gate.set_baseline(self.calibration.ear_0)
            elif self.calibration.state == CalibrationState.UNCALIBRATED:
                # If startup auto-cal is disabled, initialize immediately on first face frame
                self.calibration.instant_recenter(R, t, iris_rx, iris_ry, ear)
                self.blink_gate.set_baseline(self.calibration.ear_0)

            raw_head = self.calibration.compute_relative_head_pose(R, t)
            filt_head = tuple(
                self._head_filters[i].filter(raw_head[i], timestamp_s)
                for i in range(6)
            )

            gated_rx, gated_ry = self.blink_gate.update(iris_rx, iris_ry, ear, timestamp_s)
            raw_eye_yaw, raw_eye_pitch = self.calibration.map_iris_to_degrees(gated_rx, gated_ry)
            filt_eye_yaw = self._eye_filters[0].filter(raw_eye_yaw, timestamp_s)
            filt_eye_pitch = self._eye_filters[1].filter(raw_eye_pitch, timestamp_s)

            dz_eye_yaw, dz_eye_pitch = self._radial_eye_deadzone(
                filt_eye_yaw, filt_eye_pitch, self.config.filters.eye_deadzone_deg
            )
            clamped_eye_yaw = max(
                -self.config.filters.eye_max_yaw_deg,
                min(self.config.filters.eye_max_yaw_deg, dz_eye_yaw),
            )
            clamped_eye_pitch = max(
                -self.config.filters.eye_max_pitch_deg,
                min(self.config.filters.eye_max_pitch_deg, dz_eye_pitch),
            )

            curves = (
                self.config.curves.x,
                self.config.curves.y,
                self.config.curves.z,
                self.config.curves.yaw,
                self.config.curves.pitch,
                self.config.curves.roll,
            )
            signed_head = tuple(-filt_head[i] if curves[i].invert else filt_head[i] for i in range(6))
            signed_eye_yaw = -clamped_eye_yaw if self.config.filters.eye_invert_yaw else clamped_eye_yaw
            signed_eye_pitch = -clamped_eye_pitch if self.config.filters.eye_invert_pitch else clamped_eye_pitch

            fused_yaw = signed_head[3] + signed_eye_yaw * self.config.filters.eye_yaw_weight
            fused_pitch = signed_head[4] + signed_eye_pitch * self.config.filters.eye_pitch_weight
            fused_pre = (
                signed_head[0],
                signed_head[1],
                signed_head[2],
                fused_yaw,
                fused_pitch,
                signed_head[5],
            )

            curved = tuple(
                AxisResponseCurve.apply(fused_pre[i], curves[i], apply_invert=False)
                for i in range(6)
            )
            final_out = self.face_loss.update(True, curved, timestamp_s)

            return TrackingFrameResult(
                face_detected=True,
                blink_active=self.blink_gate.is_blinking,
                calibration_state=self.calibration.state,
                calibration_progress=self.calibration.progress,
                just_calibrated=just_calibrated,
                raw_head_pose=raw_head,
                filtered_head_pose=signed_head,  # type: ignore[arg-type]
                eye_gaze_deg=(signed_eye_yaw, signed_eye_pitch),
                fused_pre_curve=fused_pre,
                final_output=final_out,  # type: ignore[arg-type]
                iris_rel=(gated_rx, gated_ry),
            )

        # Face not detected: smooth return toward cockpit center
        decayed = self.face_loss.update(False, (0.0,) * 6, timestamp_s)
        return TrackingFrameResult(
            face_detected=False,
            blink_active=False,
            calibration_state=self.calibration.state,
            calibration_progress=self.calibration.progress,
            just_calibrated=False,
            raw_head_pose=(0.0,) * 6,
            filtered_head_pose=(0.0,) * 6,
            eye_gaze_deg=(0.0, 0.0),
            fused_pre_curve=(0.0,) * 6,
            final_output=decayed,  # type: ignore[arg-type]
            iris_rel=(0.0, 0.0),
        )
