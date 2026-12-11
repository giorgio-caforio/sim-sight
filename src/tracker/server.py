"""FastAPI + Uvicorn Web UI server with on-demand MJPEG and 30 Hz telemetry WebSocket."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Dict, Literal

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from tracker.config import TrackerConfig
from tracker.engine import TrackingEngine
from tracker.filters import AxisResponseCurve
from tracker.fusion import AXES


class CalibrationSampleRequest(BaseModel):
    target_yaw_deg: float
    target_pitch_deg: float
    duration_s: float = Field(default=0.5, ge=0.1, le=2.0)


class HotkeyLearnRequest(BaseModel):
    action: Literal["recenter", "pause"]
    timeout_s: float = Field(default=5.0, ge=1.0, le=15.0)


def create_app(engine: TrackingEngine, manage_lifespan: bool = True) -> FastAPI:
    """Create the FastAPI application wrapping a TrackingEngine instance."""

    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if manage_lifespan:
            engine.start()
        try:
            yield
        finally:
            if manage_lifespan:
                engine.stop()

    app = FastAPI(title="SimSight Head+Eye Tracker", version="0.1.0", lifespan=lifespan)

    web_dir = Path(__file__).resolve().parent / "web"
    web_dir.mkdir(parents=True, exist_ok=True)
    app.mount("/static", StaticFiles(directory=str(web_dir)), name="static")

    @app.get("/", response_class=HTMLResponse)
    def index() -> HTMLResponse:
        index_path = web_dir / "index.html"
        if index_path.exists():
            return HTMLResponse(index_path.read_text(encoding="utf-8"))
        return HTMLResponse("<h1>SimSight Tracker</h1><p>Web UI files pending.</p>")

    @app.get("/api/status")
    def get_status() -> Dict[str, object]:
        return engine.get_status()

    @app.get("/api/config")
    def get_config() -> Dict[str, object]:
        return engine.config.model_dump()

    @app.put("/api/config")
    def update_config(cfg: TrackerConfig) -> Dict[str, object]:
        return engine.update_config(cfg)

    @app.post("/api/preset/{preset_name}")
    def apply_preset(preset_name: Literal["gt_stable", "formula_fast", "truck_wide"]) -> Dict[str, object]:
        return engine.apply_preset(preset_name)

    @app.post("/api/recenter")
    def recenter() -> Dict[str, object]:
        ok = engine.recenter()
        return {"ok": ok, "telemetry": engine.get_telemetry()}

    @app.post("/api/autocalibrate")
    def autocalibrate() -> Dict[str, object]:
        engine.start_autocalibrate()
        return {"ok": True, "telemetry": engine.get_telemetry()}

    @app.post("/api/pause")
    def toggle_pause() -> Dict[str, object]:
        paused = engine.toggle_pause()
        return {"paused": paused, "telemetry": engine.get_telemetry()}

    @app.get("/api/cameras")
    async def list_cameras_endpoint() -> Dict[str, object]:
        cams = await asyncio.to_thread(engine.list_available_cameras)
        return {"cameras": cams}

    @app.get("/api/curves/preview")
    def preview_curves() -> Dict[str, object]:
        curves_cfg = engine.config.curves
        return {
            axis: AxisResponseCurve.sample_curve(getattr(curves_cfg, axis))
            for axis in AXES
        }

    @app.post("/api/calibration/5point/sample")
    async def sample_5point(req: CalibrationSampleRequest) -> Dict[str, object]:
        return await asyncio.to_thread(
            engine.sample_5point_target,
            req.target_yaw_deg,
            req.target_pitch_deg,
            req.duration_s,
        )

    @app.post("/api/calibration/5point/finish")
    def finish_5point() -> Dict[str, object]:
        try:
            matrix = engine.finish_5point_calibration()
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"gaze_matrix": matrix, "status": engine.get_status()}

    @app.post("/api/calibration/5point/reset")
    def reset_5point() -> Dict[str, object]:
        return engine.reset_5point_calibration()

    @app.post("/api/hotkeys/learn")
    async def learn_hotkey(req: HotkeyLearnRequest) -> Dict[str, object]:
        captured = await asyncio.to_thread(engine.learn_hotkey, req.action, req.timeout_s)
        if captured is None:
            return {"captured": False, "binding": None, "label": None}
        return {
            "captured": True,
            "binding": captured["binding"],
            "label": captured["label"],
            "status": engine.get_status(),
        }

    @app.get("/api/profiles")
    def list_profiles() -> Dict[str, object]:
        return {
            "active": engine.profiles.active_name,
            "profiles": engine.profiles.list_profiles(),
        }

    @app.post("/api/profiles/{name}/load")
    def load_profile(name: str) -> Dict[str, object]:
        try:
            return engine.switch_profile(name)
        except (FileNotFoundError, ValueError) as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc

    @app.post("/api/profiles/{name}/save")
    def save_profile(name: str) -> Dict[str, object]:
        try:
            return engine.save_profile_as(name)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.delete("/api/profiles/{name}")
    def delete_profile(name: str) -> Dict[str, object]:
        try:
            return engine.delete_profile(name)
        except FileNotFoundError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    @app.get("/api/video.mjpg")
    async def video_stream() -> StreamingResponse:
        async def frame_generator():
            engine.adjust_video_clients(1)
            last_sent: bytes | None = None
            try:
                while True:
                    jpg = engine.get_latest_jpeg()
                    if jpg is not None and jpg is not last_sent:
                        last_sent = jpg
                        yield (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                        )
                    await asyncio.sleep(0.04)
            finally:
                engine.adjust_video_clients(-1)

        return StreamingResponse(
            frame_generator(),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.websocket("/ws/telemetry")
    async def telemetry_ws(websocket: WebSocket) -> None:
        await websocket.accept()
        engine.adjust_ws_clients(1)
        try:
            while True:
                await websocket.send_json(engine.get_telemetry())
                await asyncio.sleep(1.0 / 30.0)
        except WebSocketDisconnect:
            pass
        finally:
            engine.adjust_ws_clients(-1)

    return app
