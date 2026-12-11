"""Unit tests for MotionInterpolator high-rate 6DoF upsampling."""

from __future__ import annotations

import pytest

from tracker.config import InterpolationConfig
from tracker.interpolator import MotionInterpolator


def _yaw_pose(yaw: float) -> tuple[float, float, float, float, float, float]:
    return (0.0, 0.0, 0.0, yaw, 0.0, 0.0)


@pytest.mark.parametrize("prediction_ms", [0.0, 4.0])
def test_spring_upsampling_25fps_to_240hz(prediction_ms: float) -> None:
    """25 FPS yaw ramp 0->10->20->30->30->30 upsamples smoothly at 240 Hz and settles."""
    cfg = InterpolationConfig(
        mode="spring",
        target_rate_hz=240,
        smooth_time_ms=28.0,
        prediction_ms=prediction_ms,
    )
    interp = MotionInterpolator(cfg)

    step_dt = 1.0 / 240.0
    keyframes = [
        (0.00, 0.0),
        (0.04, 10.0),
        (0.08, 20.0),
        (0.12, 30.0),
        (0.16, 30.0),
        (0.20, 30.0),
    ]

    key_idx = 0
    t = 0.0
    times: list[float] = []
    yaws: list[float] = []

    while t <= 0.60 + 1e-9:
        while key_idx < len(keyframes) and t + 1e-9 >= keyframes[key_idx][0]:
            kts, kyaw = keyframes[key_idx]
            interp.push_target(_yaw_pose(kyaw), sample_ts=kts, arrival_ts=kts)
            key_idx += 1
        out = interp.step(t)
        times.append(t)
        yaws.append(out[3])
        t += step_dt

    # Intermediate 240 Hz samples during active ramp (0.04s .. 0.16s) advance steadily without steps
    ramp_yaws = [y for ts, y in zip(times, yaws) if 0.04 <= ts <= 0.16]
    assert len(ramp_yaws) > 20
    for prev, curr in zip(ramp_yaws, ramp_yaws[1:]):
        assert curr > prev

    # No wild overshoot beyond 31.5 deg and stable convergence to 30.0 deg
    assert max(yaws) <= 31.5
    assert yaws[-1] == pytest.approx(30.0, abs=0.05)


def test_hermite_monotone_between_frames() -> None:
    """Hermite mode interpolates strictly monotonically inside [p0, p1] with no overshoot."""
    cfg = InterpolationConfig(mode="hermite", target_rate_hz=240)
    interp = MotionInterpolator(cfg)

    step_dt = 1.0 / 240.0
    # Prime at 0 deg, then push accelerating/decelerating/reversing segments at 25 FPS
    interp.push_target(_yaw_pose(0.0), sample_ts=0.00, arrival_ts=0.00)

    segments = [
        (0.04, 0.0, 10.0),
        (0.08, 10.0, 25.0),
        (0.12, 25.0, 26.0),   # small delta after fast motion exercises 2.5*delta clamp
        (0.16, 26.0, 12.0),   # sign reversal exercises zero-tangent clamp
    ]

    for seg_t, p0, p1 in segments:
        interp.push_target(_yaw_pose(p1), sample_ts=seg_t, arrival_ts=seg_t)
        samples: list[float] = []
        # Sample across a full 40 ms window at 240 Hz
        for k in range(1, 10):
            ts = seg_t + k * step_dt
            samples.append(interp.step(ts)[3])

        lo, hi = min(p0, p1), max(p0, p1)
        assert all(lo - 1e-12 <= val <= hi + 1e-12 for val in samples)

        if p1 > p0:
            assert all(b >= a for a, b in zip(samples, samples[1:]))
            interior = [val for val in samples if lo < val < hi]
            assert len(interior) >= 2
            assert all(b > a for a, b in zip(interior, interior[1:]))
        else:
            assert all(b <= a for a, b in zip(samples, samples[1:]))
            interior = [val for val in samples if lo < val < hi]
            assert len(interior) >= 2
            assert all(b < a for a, b in zip(interior, interior[1:]))


def test_reset_avoids_velocity_spike() -> None:
    """Calling reset() on recenter clears state and avoids velocity spikes on next frame."""
    cfg = InterpolationConfig(
        mode="spring",
        target_rate_hz=240,
        smooth_time_ms=28.0,
        prediction_ms=8.0,
    )
    interp = MotionInterpolator(cfg)

    interp.push_target(_yaw_pose(0.0), sample_ts=0.00, arrival_ts=0.00)
    interp.push_target(_yaw_pose(15.0), sample_ts=0.04, arrival_ts=0.04)
    interp.step(0.05)
    interp.push_target(_yaw_pose(35.0), sample_ts=0.08, arrival_ts=0.08)
    interp.step(0.09)

    interp.reset((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert interp.step(0.10) == (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    # First frame after reset primes without taking derivative against pre-reset 35 deg
    interp.push_target((0.5, 0.0, 0.0, 0.2, 0.0, 0.0), sample_ts=0.12, arrival_ts=0.12)
    after_prime = interp.step(0.12 + 1.0 / 240.0)
    assert after_prime[0] == pytest.approx(0.5, abs=1e-6)
    assert after_prime[3] == pytest.approx(0.2, abs=1e-6)

    # Second frame after reset has only gentle motion and zero residual spike
    interp.push_target((0.55, 0.0, 0.0, 0.25, 0.0, 0.0), sample_ts=0.16, arrival_ts=0.16)
    after_next = interp.step(0.16 + 1.0 / 240.0)
    assert 0.49 <= after_next[0] <= 0.60
    assert 0.19 <= after_next[3] <= 0.30


def test_off_mode_returns_latest_target() -> None:
    """In 'off' mode step() returns the exact latest pushed pose without smoothing."""
    cfg = InterpolationConfig(mode="off", target_rate_hz=240)
    interp = MotionInterpolator(cfg)

    assert interp.mode == "off"
    assert interp.target_rate_hz == 240

    pose1 = (1.0, 2.0, 3.0, 10.0, -5.0, 0.5)
    interp.push_target(pose1, sample_ts=0.00, arrival_ts=0.00)
    assert interp.step(0.01) == pose1
    assert interp.step(0.02) == pose1

    pose2 = (4.0, 5.0, 6.0, 20.0, -10.0, 1.5)
    interp.push_target(pose2, sample_ts=0.04, arrival_ts=0.04)
    assert interp.step(0.041) == pose2
