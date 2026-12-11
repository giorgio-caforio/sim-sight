"""Integration tests for FastAPI endpoints, profiles, 5-point calibration, and WebSocket."""

from __future__ import annotations

import numpy as np
import pytest
from fastapi.testclient import TestClient

from tracker.engine import TrackingEngine
from tracker.server import create_app


@pytest.fixture()
def client(tmp_path):
    engine = TrackingEngine(profiles_dir=tmp_path, use_hardware=False)
    app = create_app(engine, manage_lifespan=False)
    with TestClient(app) as tc:
        yield tc, engine
    engine.stop()


def test_status_config_and_presets(client) -> None:
    tc, _engine = client

    resp = tc.get("/api/status")
    assert resp.status_code == 200
    body = resp.json()
    assert body["active_profile"] == "default"
    assert "telemetry" in body
    assert body["config"]["output"]["opentrack_port"] == 4242

    # Update config via PUT /api/config
    cfg = body["config"]
    cfg["filters"]["eye_deadzone_deg"] = 5.2
    cfg["output"]["opentrack_port"] = 4343
    put_resp = tc.put("/api/config", json=cfg)
    assert put_resp.status_code == 200
    assert put_resp.json()["config"]["filters"]["eye_deadzone_deg"] == 5.2
    assert put_resp.json()["config"]["output"]["opentrack_port"] == 4343

    # Apply preset
    preset_resp = tc.post("/api/preset/formula_fast")
    assert preset_resp.status_code == 200
    assert preset_resp.json()["config"]["filters"]["head_beta"] == pytest.approx(0.08)

    # Preview curves
    curves_resp = tc.get("/api/curves/preview")
    assert curves_resp.status_code == 200
    curves = curves_resp.json()
    assert set(curves.keys()) == {"x", "y", "z", "yaw", "pitch", "roll"}
    assert len(curves["yaw"]) == 41


def test_recenter_autocalibrate_pause_and_profiles(client) -> None:
    tc, engine = client

    # Feed one synthetic pose so recenter has a valid reference pose
    engine.feed_synthetic_pose(True, np.eye(3), np.array([0.0, 0.0, 60.0]), 0.01, -0.02, 0.30, 1.0)

    rec = tc.post("/api/recenter")
    assert rec.status_code == 200
    assert rec.json()["ok"] is True
    assert rec.json()["telemetry"]["calibration_state"] == "CALIBRATED"

    auto = tc.post("/api/autocalibrate")
    assert auto.status_code == 200
    assert auto.json()["telemetry"]["calibration_state"] == "AUTO_CALIBRATING"

    pause1 = tc.post("/api/pause")
    assert pause1.status_code == 200
    assert pause1.json()["paused"] is True
    pause2 = tc.post("/api/pause")
    assert pause2.status_code == 200
    assert pause2.json()["paused"] is False

    # Profiles create, switch, delete
    save_r = tc.post("/api/profiles/iracing_gt/save")
    assert save_r.status_code == 200
    assert "iracing_gt" in save_r.json()["profiles"]

    load_default = tc.post("/api/profiles/default/load")
    assert load_default.status_code == 200
    assert load_default.json()["active_profile"] == "default"

    del_r = tc.delete("/api/profiles/iracing_gt")
    assert del_r.status_code == 200
    assert "iracing_gt" not in del_r.json()["profiles"]


def test_5point_calibration_and_websocket_telemetry(client) -> None:
    tc, engine = client
    engine.feed_synthetic_pose(True, np.eye(3), np.array([0.0, 0.0, 60.0]), 0.0, 0.0, 0.30, 1.0)
    engine.recenter()

    targets = [
        (0.0, 0.0, 0.0, 0.0),
        (0.10, 0.05, 20.0, 12.0),
        (-0.10, 0.05, -20.0, 12.0),
        (0.10, -0.05, 20.0, -12.0),
        (-0.10, -0.05, -20.0, -12.0),
    ]
    for rx, ry, ty, tp in targets:
        engine.feed_synthetic_pose(True, np.eye(3), np.array([0.0, 0.0, 60.0]), rx, ry, 0.30, 2.0)
        s_resp = tc.post(
            "/api/calibration/5point/sample",
            json={"target_yaw_deg": ty, "target_pitch_deg": tp, "duration_s": 0.1},
        )
        assert s_resp.status_code == 200

    fin = tc.post("/api/calibration/5point/finish")
    assert fin.status_code == 200
    mat = fin.json()["gaze_matrix"]
    assert len(mat) == 2 and len(mat[0]) == 3

    rst = tc.post("/api/calibration/5point/reset")
    assert rst.status_code == 200
    assert rst.json()["config"]["calibration"]["gaze_matrix"] is None

    # WebSocket telemetry push check
    with tc.websocket_connect("/ws/telemetry") as ws:
        msg = ws.receive_json()
        assert "fps" in msg
        assert "output" in msg
        assert set(msg["output"].keys()) == {"x", "y", "z", "yaw", "pitch", "roll"}
