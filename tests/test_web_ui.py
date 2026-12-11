"""Web UI asset integrity and synchronous FastAPI route verification."""

from __future__ import annotations

import json
import re
from pathlib import Path

from fastapi.routing import APIRoute

from tracker.config import FilterConfig, InterpolationConfig, TrackerConfig
from tracker.engine import TrackingEngine
from tracker.server import create_app


def test_web_ui_assets_exist_and_dom_ids_match() -> None:
    web_dir = Path(__file__).resolve().parents[1] / "src" / "tracker" / "web"
    html = (web_dir / "index.html").read_text(encoding="utf-8")
    css = (web_dir / "styles.css").read_text(encoding="utf-8")
    js = (web_dir / "app.js").read_text(encoding="utf-8")

    assert len(css) > 200
    assert "SimSight" in html
    assert "/static/app.js" in html

    html_ids = set(re.findall(r'id="([A-Za-z0-9_-]+)"', html))
    for required_id in (
        "interp_mode",
        "metricOutHz",
        "lowFpsBanner",
        "flt_eye_inv_yaw",
        "flt_eye_inv_pitch",
        "inv_head_yaw",
        "inv_head_pitch",
        "inv_head_roll",
        "inv_head_x",
        "inv_head_y",
        "inv_head_z",
        "inv_eye_yaw",
        "inv_eye_pitch",
        "wizardBriefing",
        "btnBeginWizardSteps",
        "wizardDotLabel",
    ):
        assert required_id in html_ids
    js_static_ids = set(re.findall(r'\bel\(\s*"([A-Za-z0-9_-]+)"\s*\)', js))
    missing = sorted(js_static_ids - html_ids)
    assert missing == [], f"IDs referenced in app.js but missing in index.html: {missing}"
    assert re.search(r"pitch\s*:\s*-halfV", js) is not None, (
        "Expected pitch: -halfV for top points in 5-point wizard"
    )


def test_server_index_and_sync_handlers(tmp_path) -> None:
    engine = TrackingEngine(profiles_dir=tmp_path, use_hardware=False)
    try:
        app = create_app(engine, manage_lifespan=False)
        routes = {
            r.path: r.endpoint
            for r in app.routes
            if isinstance(r, APIRoute)
        }
        put_routes = {
            r.path: r.endpoint
            for r in app.routes
            if isinstance(r, APIRoute) and "PUT" in r.methods
        }
        assert "/" in routes
        assert "/api/status" in routes
        assert "/api/config" in put_routes

        index_resp = routes["/"]()
        assert index_resp.status_code == 200
        body = index_resp.body.decode("utf-8")
        assert "SimSight" in body
        assert "/static/app.js" in body

        status_payload = routes["/api/status"]()
        assert status_payload["active_profile"] == "default"
        telemetry = status_payload["telemetry"]
        for key in (
            "camera_fps",
            "output_hz",
            "interpolation_mode",
            "low_fps_auto_exposure_warn",
            "gaze_high_gain_warn",
        ):
            assert key in telemetry

        interpolation_cfg = status_payload["config"]["interpolation"]
        assert interpolation_cfg["mode"] == "spring"
        assert interpolation_cfg["target_rate_hz"] == 240

        updated_cfg = TrackerConfig(
            interpolation=InterpolationConfig(mode="hermite", smooth_time_ms=40.0)
        )
        put_routes["/api/config"](updated_cfg)
        assert engine.interpolator.mode == "hermite"

        saved_profile = json.loads((tmp_path / "default.json").read_text(encoding="utf-8"))
        assert saved_profile["interpolation"]["mode"] == "hermite"
        assert saved_profile["interpolation"]["smooth_time_ms"] == 40.0

        eye_sep_cfg = TrackerConfig(
            interpolation=InterpolationConfig(mode="hermite", smooth_time_ms=40.0),
            filters=FilterConfig(eye_invert_pitch=True),
        )
        eye_sep_cfg.curves.pitch.invert = False
        put_routes["/api/config"](eye_sep_cfg)

        saved_profile = json.loads((tmp_path / "default.json").read_text(encoding="utf-8"))
        assert saved_profile["filters"]["eye_invert_pitch"] is True
        assert saved_profile["curves"]["pitch"]["invert"] is False
    finally:
        engine.stop()
