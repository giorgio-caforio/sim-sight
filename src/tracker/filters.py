"""Signal filtering: One-Euro filter, soft deadzone, response curves, blink gate, and face-loss decay."""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from tracker.config import AxisCurveConfig


def _smoothing_factor(dt: float, cutoff: float) -> float:
    tau = 1.0 / (2.0 * math.pi * max(cutoff, 1e-4))
    return 1.0 / (1.0 + tau / dt)


class OneEuroFilter:
    """Casiez et al. adaptive low-pass filter for low jitter at rest and low lag in motion."""

    def __init__(self, min_cutoff: float = 1.0, beta: float = 0.0, d_cutoff: float = 1.0) -> None:
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self._x_prev: Optional[float] = None
        self._dx_prev: float = 0.0
        self._t_prev: Optional[float] = None

    def configure(self, min_cutoff: float, beta: float, d_cutoff: float = 1.0) -> None:
        """Update filter tuning without resetting state."""
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff

    def reset(self) -> None:
        """Clear filter history."""
        self._x_prev = None
        self._dx_prev = 0.0
        self._t_prev = None

    def filter(self, value: float, timestamp_s: float) -> float:
        """Filter a scalar sample at monotonic timestamp_s."""
        if self._x_prev is None or self._t_prev is None:
            self._x_prev = value
            self._dx_prev = 0.0
            self._t_prev = timestamp_s
            return value

        dt = max(timestamp_s - self._t_prev, 1e-4)
        self._t_prev = timestamp_s

        dx = (value - self._x_prev) / dt
        alpha_d = _smoothing_factor(dt, self.d_cutoff)
        dx_hat = alpha_d * dx + (1.0 - alpha_d) * self._dx_prev
        self._dx_prev = dx_hat

        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        alpha = _smoothing_factor(dt, cutoff)
        x_hat = alpha * value + (1.0 - alpha) * self._x_prev
        self._x_prev = x_hat
        return x_hat


def soft_deadzone(value: float, deadzone: float, knee_ratio: float = 0.5) -> float:
    """C1-continuous deadzone with smooth quadratic knee to eliminate stick-slip."""
    if deadzone <= 0.0:
        return value
    abs_v = abs(value)
    if abs_v <= deadzone:
        return 0.0
    u = abs_v - deadzone
    knee = max(1e-6, deadzone * knee_ratio)
    if u < knee:
        return math.copysign((u * u) / (2.0 * knee), value)
    return math.copysign(u - 0.5 * knee, value)


class AxisResponseCurve:
    """Non-linear response curve shared by real-time pipeline and Web UI preview."""

    REFERENCE_SPAN = 25.0

    @classmethod
    def apply(cls, value: float, cfg: AxisCurveConfig, apply_invert: bool = True) -> float:
        """Apply enable check, deadzone, power curve, gain, clamp, and optional invert."""
        if not cfg.enabled:
            return 0.0

        u = soft_deadzone(value, cfg.deadzone)
        if u == 0.0:
            return 0.0

        norm = min(abs(u) / cls.REFERENCE_SPAN, 4.0)
        curved = math.copysign((cls.REFERENCE_SPAN * (norm ** cfg.exponent)) * cfg.gain, u)
        clamped = max(-cfg.max_output, min(cfg.max_output, curved))
        return -clamped if (apply_invert and cfg.invert) else clamped

    @classmethod
    def sample_curve(
        cls,
        cfg: AxisCurveConfig,
        max_input: float = 40.0,
        points: int = 41,
        apply_invert: bool = False,
    ) -> List[Tuple[float, float]]:
        """Generate (input, output) coordinate pairs for plotting the axis curve."""
        if points < 2:
            points = 2
        step = (2.0 * max_input) / (points - 1)
        result: List[Tuple[float, float]] = []
        for idx in range(points):
            x_in = -max_input + idx * step
            result.append((round(x_in, 3), round(cls.apply(x_in, cfg, apply_invert=apply_invert), 3)))
        return result


class BlinkGate:
    """Freezes eye gaze vector during eye blinks to prevent vertical camera spikes."""

    def __init__(self, ratio_threshold: float = 0.65, hold_ms: int = 150) -> None:
        self.ratio_threshold = ratio_threshold
        self.hold_ms = hold_ms
        self._ear_baseline: float = 0.28
        self._last_valid_gaze: Tuple[float, float] = (0.0, 0.0)
        self._hold_until_s: float = 0.0
        self.is_blinking: bool = False

    def configure(self, ratio_threshold: float, hold_ms: int) -> None:
        """Update blink detection sensitivity and hold duration."""
        self.ratio_threshold = ratio_threshold
        self.hold_ms = hold_ms

    def set_baseline(self, ear_baseline: float) -> None:
        """Set open-eye baseline from neutral calibration."""
        if ear_baseline > 0.08:
            self._ear_baseline = ear_baseline

    def reset(self) -> None:
        """Reset held gaze state."""
        self._last_valid_gaze = (0.0, 0.0)
        self._hold_until_s = 0.0
        self.is_blinking = False

    def update(self, rx: float, ry: float, ear: float, timestamp_s: float) -> Tuple[float, float]:
        """Return (rx, ry), holding the previous open-eye gaze while blinking."""
        threshold = max(0.12, self._ear_baseline * self.ratio_threshold)
        if ear < threshold:
            self._hold_until_s = timestamp_s + (self.hold_ms / 1000.0)
            self.is_blinking = True
            return self._last_valid_gaze

        if timestamp_s < self._hold_until_s:
            self.is_blinking = True
            return self._last_valid_gaze

        # Slowly adapt open-eye baseline when eyes are clearly open
        if ear > threshold * 1.15:
            self._ear_baseline = 0.98 * self._ear_baseline + 0.02 * ear

        self.is_blinking = False
        self._last_valid_gaze = (rx, ry)
        return rx, ry


class FaceLossSmoother:
    """Holds output briefly on transient tracking loss, then smoothly returns to center."""

    HOLD_S = 0.15

    def __init__(self, return_duration_s: float = 1.0) -> None:
        self.return_duration_s = max(0.1, return_duration_s)
        self._lost_since_s: Optional[float] = None
        self._last_output: List[float] = [0.0] * 6

    def configure(self, return_duration_s: float) -> None:
        """Update smooth-return time constant."""
        self.return_duration_s = max(0.1, return_duration_s)

    def reset(self) -> None:
        """Clear lost state and zero output."""
        self._lost_since_s = None
        self._last_output = [0.0] * 6

    def update(self, face_detected: bool, pose_6dof: Tuple[float, ...], timestamp_s: float) -> Tuple[float, ...]:
        """Pass through valid pose or smoothly decay toward center when face is lost."""
        if face_detected:
            self._lost_since_s = None
            self._last_output = list(pose_6dof)
            return pose_6dof

        if self._lost_since_s is None:
            self._lost_since_s = timestamp_s
            return tuple(self._last_output)

        elapsed = timestamp_s - self._lost_since_s
        if elapsed <= self.HOLD_S:
            return tuple(self._last_output)

        decay_elapsed = elapsed - self.HOLD_S
        alpha = max(0.0, 1.0 - (decay_elapsed / self.return_duration_s))
        # Smooth cubic ease-out toward center
        factor = alpha * alpha * (3.0 - 2.0 * alpha) if alpha > 0.0 else 0.0
        return tuple(v * factor for v in self._last_output)
