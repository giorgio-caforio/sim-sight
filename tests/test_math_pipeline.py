"""Unit tests for the Wave 1 math, filter, calibration, and fusion pipeline."""

from __future__ import annotations

import math

import numpy as np
import pytest

from tracker.calibration import (
    CalibrationManager,
    CalibrationState,
    euler_deg_to_rotation_matrix,
)
from tracker.config import CalibrationConfig, ProfileManager, TrackerConfig
from tracker.filters import AxisResponseCurve, BlinkGate, FaceLossSmoother, OneEuroFilter
from tracker.fusion import PoseFusionPipeline


def test_one_euro_filter_suppresses_jitter_and_tracks_step() -> None:
    flt = OneEuroFilter(min_cutoff=0.8, beta=0.05)
    rng = np.random.default_rng(42)

    # Jitter around 0.0 at 60 Hz
    t = 0.0
    outputs = []
    for _ in range(120):
        t += 1.0 / 60.0
        outputs.append(flt.filter(float(rng.normal(0.0, 0.8)), t))

    assert np.std(outputs[30:]) < 0.45

    # Rapid step to 30.0 should converge quickly because beta scales cutoff up
    for _ in range(15):
        t += 1.0 / 60.0
        val = flt.filter(30.0, t)
    assert val > 27.0


def test_blink_gate_freezes_gaze_during_blink() -> None:
    gate = BlinkGate(ratio_threshold=0.65, hold_ms=150)
    gate.set_baseline(0.30)

    rx, ry = gate.update(0.12, 0.02, ear=0.30, timestamp_s=1.00)
    assert (rx, ry) == (0.12, 0.02)
    assert not gate.is_blinking

    # Sudden vertical eye spike during blink (EAR drops to 0.08)
    rx_b, ry_b = gate.update(0.10, -0.40, ear=0.08, timestamp_s=1.02)
    assert (rx_b, ry_b) == (0.12, 0.02)
    assert gate.is_blinking

    # Still inside 150ms hold immediately after eye opens
    rx_h, ry_h = gate.update(0.14, -0.15, ear=0.29, timestamp_s=1.08)
    assert (rx_h, ry_h) == (0.12, 0.02)
    assert gate.is_blinking

    # After hold expires, tracking resumes
    rx_ok, ry_ok = gate.update(0.15, 0.03, ear=0.30, timestamp_s=1.20)
    assert (rx_ok, ry_ok) == (0.15, 0.03)
    assert not gate.is_blinking


def test_startup_auto_calibration_convergence_and_motion_rejection() -> None:
    cfg = CalibrationConfig(auto_calibrate_on_startup=True, startup_duration_s=1.0)
    cal = CalibrationManager(cfg)
    assert cal.state == CalibrationState.AUTO_CALIBRATING

    R_neutral = euler_deg_to_rotation_matrix(5.0, -15.0, 2.0)
    t_neutral = np.array([1.0, -2.0, 55.0])

    # Unstable head motion must not calibrate
    for i in range(40):
        yaw_osc = 12.0 * math.sin(i * 0.4)
        done = cal.feed_startup_sample(
            euler_deg_to_rotation_matrix(yaw_osc, -15.0, 0.0),
            t_neutral,
            0.0,
            0.0,
            0.29,
            timestamp_s=i * 0.03,
        )
        assert not done
    assert cal.state == CalibrationState.AUTO_CALIBRATING

    # Hold steady for >1.0s -> should calibrate cleanly
    cal.start_auto_calibration()
    done_seen = False
    for i in range(75):
        if cal.feed_startup_sample(
            R_neutral,
            t_neutral,
            0.02,
            -0.01,
            0.30,
            timestamp_s=10.0 + i * (1.0 / 60.0),
        ):
            done_seen = True
            break

    assert done_seen
    assert cal.state == CalibrationState.CALIBRATED
    assert np.allclose(cal.iris_0, (0.02, -0.01))


def test_cross_axis_decoupling_for_tilted_webcam() -> None:
    """When webcam sits high (pitched 20 deg down), pure driver yaw must yield pure yaw without roll."""
    cfg = CalibrationConfig(auto_calibrate_on_startup=False)
    cal = CalibrationManager(cfg)

    # Neutral pose seen by a webcam pitched 20 deg downward -> head appears pitched +20 deg
    R_0 = euler_deg_to_rotation_matrix(0.0, 20.0, 0.0)
    t_0 = np.array([0.0, 5.0, 60.0])
    cal.instant_recenter(R_0, t_0, 0.0, 0.0, 0.28)

    # Driver turns head purely 25 deg right in their own coordinate frame
    R_turn = R_0 @ euler_deg_to_rotation_matrix(25.0, 0.0, 0.0)
    x, y, z, yaw, pitch, roll = cal.compute_relative_head_pose(R_turn, t_0)

    assert abs(x) < 1e-6 and abs(y) < 1e-6 and abs(z) < 1e-6
    assert yaw == pytest.approx(25.0, abs=0.05)
    assert pitch == pytest.approx(0.0, abs=0.05)
    assert roll == pytest.approx(0.0, abs=0.05)


def test_5point_gaze_calibration_accuracy() -> None:
    cfg = CalibrationConfig(auto_calibrate_on_startup=False)
    cal = CalibrationManager(cfg)
    cal.instant_recenter(np.eye(3), np.zeros(3), 0.01, -0.01, 0.28)

    # Synthetic affine gaze relationship
    samples = []
    targets = [(0.0, 0.0), (-20.0, 12.0), (20.0, 12.0), (20.0, -12.0), (-20.0, -12.0)]
    for ty, tp in targets:
        rx = 0.01 + ty / 130.0
        ry = -0.01 + tp / 100.0
        samples.append((rx, ry, ty, tp))

    cfg.gaze_matrix = cal.fit_5point_gaze(samples)
    mapped_y, mapped_p = cal.map_iris_to_degrees(0.01 + 15.0 / 130.0, -0.01 - 8.0 / 100.0)
    assert mapped_y == pytest.approx(15.0, abs=0.25)
    assert mapped_p == pytest.approx(-8.0, abs=0.25)


def test_pose_fusion_eye_deadzone_and_face_loss(tmp_path) -> None:
    cfg = TrackerConfig()
    cfg.calibration.auto_calibrate_on_startup = False
    cfg.filters.eye_deadzone_deg = 4.0
    cfg.curves.yaw.deadzone = 0.0
    cfg.curves.yaw.exponent = 1.0
    cfg.curves.yaw.gain = 2.0

    pipeline = PoseFusionPipeline(cfg)
    R_0 = np.eye(3)
    t_0 = np.array([0.0, 0.0, 60.0])

    # Frame 0: initializes neutral center
    res0 = pipeline.process(True, R_0, t_0, 0.0, 0.0, 0.30, timestamp_s=1.0)
    assert res0.final_output[3] == pytest.approx(0.0, abs=1e-4)

    # Micro-saccade within eye_deadzone_deg (~1.4 deg < 4.0 deg) -> eye output stays 0
    res_micro = pipeline.process(True, R_0, t_0, 0.01, 0.0, 0.30, timestamp_s=1.02)
    assert res_micro.eye_gaze_deg == (0.0, 0.0)

    # Large glance + head turn
    R_turn = euler_deg_to_rotation_matrix(10.0, 0.0, 0.0)
    for step in range(2, 25):
        res_turn = pipeline.process(True, R_turn, t_0, 0.08, 0.0, 0.30, timestamp_s=1.0 + step * 0.016)
    assert res_turn.final_output[3] > 20.0

    # Face lost -> decays smoothly back to 0.0
    res_lost_mid = pipeline.process(False, None, None, 0.0, 0.0, 0.0, timestamp_s=2.0)
    assert res_lost_mid.final_output[3] > 0.0
    res_lost_end = pipeline.process(False, None, None, 0.0, 0.0, 0.0, timestamp_s=3.5)
    assert res_lost_end.final_output[3] == pytest.approx(0.0, abs=1e-4)

    # ProfileManager persistence round-trip
    pm = ProfileManager(tmp_path)
    assert "default" in pm.list_profiles()
    pm.save(cfg, "acc_gt3")
    loaded = pm.load("acc_gt3")
    assert loaded.filters.eye_deadzone_deg == 4.0
    assert AxisResponseCurve.apply(0.0, loaded.curves.yaw) == 0.0


def test_independent_head_and_eye_axis_inversion() -> None:
    """Head curve invert and eye_invert_pitch must invert their respective axes independently."""
    R_0 = np.eye(3)
    R_pitch = euler_deg_to_rotation_matrix(0.0, 10.0, 0.0)
    t_0 = np.array([0.0, 0.0, 60.0])

    cases = [
        (False, False, 14.4),
        (False, True, 5.6),
        (True, False, -5.6),
        (True, True, -14.4),
    ]

    for head_invert, eye_invert, expected_pitch in cases:
        cfg = TrackerConfig()
        cfg.calibration.auto_calibrate_on_startup = False
        cfg.filters.eye_deadzone_deg = 0.0
        cfg.filters.eye_pitch_weight = 0.5
        cfg.filters.eye_max_pitch_deg = 15.0
        cfg.filters.head_min_cutoff = 10.0
        cfg.filters.eye_min_cutoff = 10.0
        cfg.curves.pitch.deadzone = 0.0
        cfg.curves.pitch.exponent = 1.0
        cfg.curves.pitch.gain = 1.0
        cfg.curves.pitch.invert = head_invert
        cfg.filters.eye_invert_pitch = eye_invert

        pipeline = PoseFusionPipeline(cfg)
        pipeline.process(True, R_0, t_0, 0.0, 0.0, 0.30, timestamp_s=1.0)

        res = None
        for step in range(1, 31):
            res = pipeline.process(True, R_pitch, t_0, 0.0, 0.08, 0.30, timestamp_s=1.0 + step * 0.02)

        assert res is not None
        assert res.final_output[4] == pytest.approx(expected_pitch, abs=0.1)
        if not head_invert and eye_invert:
            assert res.eye_gaze_deg[1] < 0.0

    preset_cfg = TrackerConfig()
    preset_cfg.filters.eye_invert_pitch = True
    preset_cfg.apply_preset("gt_stable")
    assert preset_cfg.filters.eye_invert_pitch is True


def test_legacy_profile_eye_invert_migration() -> None:
    """Legacy profiles without eye_invert_* inherit curve invert flags unless explicitly set."""
    legacy_cfg = TrackerConfig.model_validate(
        {
            "curves": {"yaw": {"invert": True}, "pitch": {"invert": False}},
            "filters": {"head_min_cutoff": 0.5},
        }
    )
    assert legacy_cfg.filters.eye_invert_yaw is True
    assert legacy_cfg.filters.eye_invert_pitch is False

    explicit_cfg = TrackerConfig.model_validate(
        {
            "curves": {"yaw": {"invert": True}, "pitch": {"invert": False}},
            "filters": {"head_min_cutoff": 0.5, "eye_invert_yaw": False},
        }
    )
    assert explicit_cfg.filters.eye_invert_yaw is False
    assert explicit_cfg.filters.eye_invert_pitch is False

