"""High-rate 6DoF motion upsampling and interpolation (e.g. 25-60 FPS -> 240 Hz)."""

from __future__ import annotations

import math
import threading
from typing import List, Optional, Tuple

from tracker.config import InterpolationConfig

Pose6DoF = Tuple[float, float, float, float, float, float]


def _clamp_monotone_tangent(cand: float, delta: float) -> float:
    """Clamp a Hermite tangent so the cubic segment remains monotone on [0, 1]."""
    if delta == 0.0 or cand * delta <= 0.0:
        return 0.0
    max_mag = 2.5 * abs(delta)
    if cand > max_mag:
        return max_mag
    if cand < -max_mag:
        return -max_mag
    return cand


class MotionInterpolator:
    """Thread-safe 6DoF interpolator using pure-Python floats in the fast path."""

    def __init__(self, config: InterpolationConfig) -> None:
        self._lock = threading.Lock()
        self._mode: str = config.mode
        self._target_rate_hz: int = config.target_rate_hz
        self._smooth_time_ms: float = float(config.smooth_time_ms)
        self._prediction_ms: float = float(config.prediction_ms)

        self._x: List[float] = [0.0] * 6
        self._v: List[float] = [0.0] * 6
        self._v_est: List[float] = [0.0] * 6
        self._latest: List[float] = [0.0] * 6
        self._p0: List[float] = [0.0] * 6
        self._p1: List[float] = [0.0] * 6
        self._m0: List[float] = [0.0] * 6
        self._m1: List[float] = [0.0] * 6
        self._prev_m1: List[float] = [0.0] * 6

        self._primed: bool = False
        self._last_sample_ts: float = 0.0
        self._last_arrival_ts: float = 0.0
        self._last_step_ts: Optional[float] = None
        self._seg_start: float = 0.0
        self._seg_dur: float = 1.0 / 60.0
        self._cam_dt: float = 1.0 / 60.0

    def configure(self, config: InterpolationConfig) -> None:
        """Update interpolation settings atomically."""
        with self._lock:
            self._mode = config.mode
            self._target_rate_hz = config.target_rate_hz
            self._smooth_time_ms = float(config.smooth_time_ms)
            self._prediction_ms = float(config.prediction_ms)

    @property
    def mode(self) -> str:
        """Current interpolation mode ('spring', 'hermite', or 'off')."""
        with self._lock:
            return self._mode

    @property
    def target_rate_hz(self) -> int:
        """Configured output sampling rate in Hz."""
        with self._lock:
            return self._target_rate_hz

    def reset(self, pose: Tuple[float, ...] = (0.0,) * 6) -> None:
        """Reset interpolator state to *pose* and clear velocities to avoid spikes."""
        with self._lock:
            for i in range(6):
                val = float(pose[i])
                self._x[i] = val
                self._latest[i] = val
                self._p0[i] = val
                self._p1[i] = val
                self._v[i] = 0.0
                self._v_est[i] = 0.0
                self._m0[i] = 0.0
                self._m1[i] = 0.0
                self._prev_m1[i] = 0.0
            self._primed = False
            self._last_step_ts = None

    def notify_unpaused(self, now_ts: float) -> None:
        """Re-anchor timestamps and zero estimated velocity on resume from pause."""
        with self._lock:
            self._last_step_ts = now_ts
            self._last_arrival_ts = now_ts
            for i in range(6):
                self._v_est[i] = 0.0

    def push_target(self, pose: Tuple[float, ...], sample_ts: float, arrival_ts: float) -> None:
        """Ingest a new 6DoF camera sample with capture and arrival timestamps."""
        with self._lock:
            dt_s = sample_ts - self._last_sample_ts
            if not self._primed or dt_s > 0.25 or dt_s <= 1e-5:
                for i in range(6):
                    val = float(pose[i])
                    self._x[i] = val
                    self._p0[i] = val
                    self._p1[i] = val
                    self._latest[i] = val
                    self._v[i] = 0.0
                    self._v_est[i] = 0.0
                    self._m0[i] = 0.0
                    self._m1[i] = 0.0
                    self._prev_m1[i] = 0.0
                self._last_sample_ts = sample_ts
                self._last_arrival_ts = arrival_ts
                self._seg_start = arrival_ts
                self._primed = True
                return

            clamped_dt = dt_s
            if clamped_dt < 0.004:
                clamped_dt = 0.004
            elif clamped_dt > 0.100:
                clamped_dt = 0.100
            self._cam_dt = 0.8 * self._cam_dt + 0.2 * clamped_dt
            self._seg_dur = self._cam_dt
            self._seg_start = arrival_ts

            for i in range(6):
                prev_val = self._latest[i]
                next_val = float(pose[i])
                raw_v = (next_val - prev_val) / dt_s
                if -0.15 < raw_v < 0.15:
                    raw_v = 0.0
                self._v_est[i] = 0.55 * raw_v + 0.45 * self._v_est[i]

                self._p0[i] = prev_val
                self._p1[i] = next_val
                delta = next_val - prev_val
                m0_i = _clamp_monotone_tangent(self._prev_m1[i], delta)
                m1_i = _clamp_monotone_tangent(raw_v * self._cam_dt, delta)
                self._m0[i] = m0_i
                self._m1[i] = m1_i
                self._prev_m1[i] = m1_i
                self._latest[i] = next_val

            self._last_sample_ts = sample_ts
            self._last_arrival_ts = arrival_ts

    def step(self, now_ts: float) -> Pose6DoF:
        """Advance and sample the interpolated 6DoF pose at *now_ts*."""
        with self._lock:
            mode = self._mode
            latest = self._latest
            if not self._primed or mode == "off":
                self._last_step_ts = now_ts
                return (latest[0], latest[1], latest[2], latest[3], latest[4], latest[5])

            if mode == "spring":
                if self._last_step_ts is None:
                    dt = 1.0 / 240.0
                else:
                    dt = now_ts - self._last_step_ts
                    if dt < 1e-5:
                        dt = 1e-5
                    elif dt > 0.05:
                        dt = 0.05
                self._last_step_ts = now_ts

                cam_dt = self._cam_dt
                tau_eff = self._smooth_time_ms * 0.001
                min_tau = 1.15 * cam_dt
                if tau_eff < min_tau:
                    tau_eff = min_tau
                omega = 2.0 / tau_eff
                exp_term = math.exp(-omega * dt)

                age = now_ts - self._last_arrival_ts
                if age < 0.0:
                    age = 0.0
                pred_s = self._prediction_ms * 0.001
                if pred_s > 0.0 and age < 2.0 * cam_dt:
                    decay_tau = cam_dt if cam_dt > 0.012 else 0.012
                    lead = pred_s * math.exp(-age / decay_tau)
                else:
                    lead = 0.0

                x = self._x
                v = self._v
                v_est = self._v_est
                for i in range(6):
                    lead_offset = v_est[i] * lead
                    if lead_offset > 12.0:
                        lead_offset = 12.0
                    elif lead_offset < -12.0:
                        lead_offset = -12.0
                    target_i = latest[i] + lead_offset
                    diff = x[i] - target_i
                    temp = (v[i] + omega * diff) * dt
                    v[i] = (v[i] - omega * temp) * exp_term
                    x[i] = target_i + (diff + temp) * exp_term
                return (x[0], x[1], x[2], x[3], x[4], x[5])

            if mode == "hermite":
                self._last_step_ts = now_ts
                seg_dur = self._seg_dur if self._seg_dur > 1e-3 else 1e-3
                u = (now_ts - self._seg_start) / seg_dur
                if u <= 0.0:
                    p0 = self._p0
                    return (p0[0], p0[1], p0[2], p0[3], p0[4], p0[5])
                if u >= 1.0:
                    p1 = self._p1
                    return (p1[0], p1[1], p1[2], p1[3], p1[4], p1[5])

                u2 = u * u
                u3 = u2 * u
                h00 = 2.0 * u3 - 3.0 * u2 + 1.0
                h10 = u3 - 2.0 * u2 + u
                h01 = -2.0 * u3 + 3.0 * u2
                h11 = u3 - u2
                p0 = self._p0
                p1 = self._p1
                m0 = self._m0
                m1 = self._m1
                return (
                    h00 * p0[0] + h10 * m0[0] + h01 * p1[0] + h11 * m1[0],
                    h00 * p0[1] + h10 * m0[1] + h01 * p1[1] + h11 * m1[1],
                    h00 * p0[2] + h10 * m0[2] + h01 * p1[2] + h11 * m1[2],
                    h00 * p0[3] + h10 * m0[3] + h01 * p1[3] + h11 * m1[3],
                    h00 * p0[4] + h10 * m0[4] + h01 * p1[4] + h11 * m1[4],
                    h00 * p0[5] + h10 * m0[5] + h01 * p1[5] + h11 * m1[5],
                )

            self._last_step_ts = now_ts
            return (latest[0], latest[1], latest[2], latest[3], latest[4], latest[5])
