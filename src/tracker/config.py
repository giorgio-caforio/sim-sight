"""Configuration schemas, filter presets, and thread-safe profile persistence."""

from __future__ import annotations

import json
import os
import threading
from pathlib import Path
from typing import Dict, List, Literal, Optional

from pydantic import BaseModel, Field, model_validator


class CameraConfig(BaseModel):
    """Webcam capture and hardware exposure parameters."""

    device_index: int = Field(default=0, ge=0, le=16)
    width: int = Field(default=640, ge=160, le=3840)
    height: int = Field(default=480, ge=120, le=2160)
    fps: int = Field(default=60, ge=15, le=240)
    auto_exposure: bool = False
    exposure: float = Field(default=-6.0, ge=-13.0, le=0.0)
    gain: float = Field(default=0.0, ge=0.0, le=255.0)
    flip_horizontal: bool = True


class FilterConfig(BaseModel):
    """One-Euro filter, eye fusion, blink-gate, and face-loss parameters."""

    head_min_cutoff: float = Field(default=0.8, ge=0.05, le=10.0)
    head_beta: float = Field(default=0.04, ge=0.0, le=1.0)
    head_d_cutoff: float = Field(default=1.0, ge=0.1, le=10.0)
    eye_min_cutoff: float = Field(default=1.2, ge=0.05, le=10.0)
    eye_beta: float = Field(default=0.02, ge=0.0, le=1.0)
    eye_deadzone_deg: float = Field(default=3.5, ge=0.0, le=15.0)
    eye_max_yaw_deg: float = Field(default=12.0, ge=0.0, le=35.0)
    eye_max_pitch_deg: float = Field(default=8.0, ge=0.0, le=25.0)
    eye_yaw_weight: float = Field(default=0.45, ge=0.0, le=2.0)
    eye_pitch_weight: float = Field(default=0.35, ge=0.0, le=2.0)
    eye_invert_yaw: bool = False
    eye_invert_pitch: bool = False
    blink_ear_ratio_threshold: float = Field(default=0.65, ge=0.2, le=0.95)
    blink_hold_ms: int = Field(default=150, ge=0, le=600)
    face_loss_return_s: float = Field(default=1.0, ge=0.1, le=5.0)


FILTER_PRESETS: Dict[str, Dict[str, float]] = {
    "gt_stable": {
        "head_min_cutoff": 0.65,
        "head_beta": 0.035,
        "head_d_cutoff": 1.0,
        "eye_min_cutoff": 1.0,
        "eye_beta": 0.015,
        "eye_deadzone_deg": 4.0,
        "eye_max_yaw_deg": 10.0,
        "eye_max_pitch_deg": 7.0,
        "eye_yaw_weight": 0.40,
        "eye_pitch_weight": 0.30,
    },
    "formula_fast": {
        "head_min_cutoff": 1.2,
        "head_beta": 0.08,
        "head_d_cutoff": 1.2,
        "eye_min_cutoff": 1.6,
        "eye_beta": 0.04,
        "eye_deadzone_deg": 2.5,
        "eye_max_yaw_deg": 14.0,
        "eye_max_pitch_deg": 9.0,
        "eye_yaw_weight": 0.55,
        "eye_pitch_weight": 0.40,
    },
    "truck_wide": {
        "head_min_cutoff": 0.5,
        "head_beta": 0.03,
        "head_d_cutoff": 1.0,
        "eye_min_cutoff": 0.9,
        "eye_beta": 0.015,
        "eye_deadzone_deg": 4.5,
        "eye_max_yaw_deg": 15.0,
        "eye_max_pitch_deg": 10.0,
        "eye_yaw_weight": 0.50,
        "eye_pitch_weight": 0.35,
    },
}


class AxisCurveConfig(BaseModel):
    """Response curve configuration for a single 6DoF axis."""

    enabled: bool = True
    gain: float = Field(default=1.0, ge=0.0, le=10.0)
    exponent: float = Field(default=1.25, ge=0.5, le=3.0)
    deadzone: float = Field(default=0.5, ge=0.0, le=15.0)
    max_output: float = Field(default=45.0, ge=1.0, le=180.0)
    invert: bool = False


class CurvesConfig(BaseModel):
    """Per-axis response curves for X, Y, Z (cm) and Yaw, Pitch, Roll (deg)."""

    x: AxisCurveConfig = Field(
        default_factory=lambda: AxisCurveConfig(gain=1.5, exponent=1.25, deadzone=0.5, max_output=25.0)
    )
    y: AxisCurveConfig = Field(
        default_factory=lambda: AxisCurveConfig(gain=1.2, exponent=1.25, deadzone=0.5, max_output=15.0)
    )
    z: AxisCurveConfig = Field(
        default_factory=lambda: AxisCurveConfig(gain=1.2, exponent=1.25, deadzone=0.5, max_output=25.0)
    )
    yaw: AxisCurveConfig = Field(
        default_factory=lambda: AxisCurveConfig(gain=2.8, exponent=1.25, deadzone=0.5, max_output=75.0)
    )
    pitch: AxisCurveConfig = Field(
        default_factory=lambda: AxisCurveConfig(gain=2.2, exponent=1.25, deadzone=0.5, max_output=45.0)
    )
    roll: AxisCurveConfig = Field(
        default_factory=lambda: AxisCurveConfig(gain=1.0, exponent=1.25, deadzone=0.5, max_output=25.0)
    )


class CalibrationConfig(BaseModel):
    """Startup auto-calibration, camera mount offset, and 5-point gaze calibration."""

    auto_calibrate_on_startup: bool = True
    startup_duration_s: float = Field(default=1.5, ge=0.5, le=5.0)
    stability_deg_threshold: float = Field(default=2.5, ge=0.3, le=15.0)
    stability_cm_threshold: float = Field(default=1.5, ge=0.2, le=10.0)
    audio_beep: bool = True
    camera_pitch_offset_deg: float = Field(default=0.0, ge=-45.0, le=45.0)
    camera_yaw_offset_deg: float = Field(default=0.0, ge=-45.0, le=45.0)
    calib_screen_fov_h_deg: float = Field(default=40.0, ge=10.0, le=120.0)
    calib_screen_fov_v_deg: float = Field(default=24.0, ge=8.0, le=80.0)
    gaze_matrix: Optional[List[List[float]]] = None
    default_eye_gain_yaw: float = Field(default=140.0, ge=20.0, le=400.0)
    default_eye_gain_pitch: float = Field(default=110.0, ge=20.0, le=400.0)


class OutputConfig(BaseModel):
    """Simulator output protocol configuration."""

    opentrack_udp_enabled: bool = True
    opentrack_host: str = "127.0.0.1"
    opentrack_port: int = Field(default=4242, ge=1024, le=65535)
    freetrack_shm_enabled: bool = False


class HotkeyConfig(BaseModel):
    """Global keyboard or USB steering wheel bindings."""

    recenter_binding: str = "KEY:123"  # VK_F12
    pause_binding: str = "KEY:120"  # VK_F9


class InterpolationConfig(BaseModel):
    """High-rate 6DoF motion upsampling / interpolation settings."""

    mode: Literal["spring", "hermite", "off"] = "spring"
    target_rate_hz: int = Field(default=240, ge=60, le=500)
    smooth_time_ms: float = Field(default=28.0, ge=5.0, le=150.0)
    prediction_ms: float = Field(default=4.0, ge=0.0, le=25.0)


class TrackerConfig(BaseModel):
    """Complete tracker configuration stored inside a profile."""

    camera: CameraConfig = Field(default_factory=CameraConfig)
    filters: FilterConfig = Field(default_factory=FilterConfig)
    curves: CurvesConfig = Field(default_factory=CurvesConfig)
    calibration: CalibrationConfig = Field(default_factory=CalibrationConfig)
    output: OutputConfig = Field(default_factory=OutputConfig)
    hotkeys: HotkeyConfig = Field(default_factory=HotkeyConfig)
    interpolation: InterpolationConfig = Field(default_factory=InterpolationConfig)

    @model_validator(mode="before")
    @classmethod
    def _migrate_legacy_eye_inversion(cls, data: object) -> object:
        """Preserve existing combined inversion behavior on legacy JSON profiles lacking eye_invert_*."""
        if not isinstance(data, dict):
            return data
        curves = data.get("curves")
        filters = data.get("filters")
        if not isinstance(curves, dict) or (filters is not None and not isinstance(filters, dict)):
            return data

        filters_dict = dict(filters) if isinstance(filters, dict) else {}
        changed = False
        if "eye_invert_yaw" not in filters_dict and isinstance(curves.get("yaw"), dict):
            if "invert" in curves["yaw"]:
                filters_dict["eye_invert_yaw"] = bool(curves["yaw"]["invert"])
                changed = True
        if "eye_invert_pitch" not in filters_dict and isinstance(curves.get("pitch"), dict):
            if "invert" in curves["pitch"]:
                filters_dict["eye_invert_pitch"] = bool(curves["pitch"]["invert"])
                changed = True

        if not changed:
            return data
        out = dict(data)
        out["filters"] = filters_dict
        return out

    def apply_preset(self, preset_name: Literal["gt_stable", "formula_fast", "truck_wide"]) -> None:
        """Apply a named filter preset in place."""
        values = FILTER_PRESETS.get(preset_name)
        if values is None:
            raise ValueError(f"Unknown preset: {preset_name}")
        updated = self.filters.model_copy(update=values)
        self.filters = updated


class ProfileManager:
    """Manages JSON profile storage in a directory with atomic writes."""

    def __init__(self, profiles_dir: Path | str = "profiles") -> None:
        self.profiles_dir = Path(profiles_dir)
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._active_file = self.profiles_dir / "_active.json"
        self.active_name = self._init_default_and_active()

    @staticmethod
    def sanitize_name(name: str) -> str:
        """Restrict profile names to safe filename characters."""
        cleaned = "".join(ch for ch in name.strip() if ch.isalnum() or ch in ("-", "_", " "))
        cleaned = cleaned.strip().replace(" ", "_")
        if not cleaned or cleaned.startswith("_"):
            raise ValueError(f"Invalid profile name: {name!r}")
        return cleaned

    def _profile_path(self, name: str) -> Path:
        return self.profiles_dir / f"{self.sanitize_name(name)}.json"

    def _atomic_write_json(self, path: Path, payload: dict) -> None:
        tmp_path = path.with_suffix(".tmp")
        tmp_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        os.replace(tmp_path, path)

    def _init_default_and_active(self) -> str:
        with self._lock:
            default_path = self.profiles_dir / "default.json"
            if not default_path.exists():
                self._atomic_write_json(default_path, TrackerConfig().model_dump())

            if self._active_file.exists():
                try:
                    data = json.loads(self._active_file.read_text(encoding="utf-8"))
                    candidate = str(data.get("active", "default"))
                    if (self.profiles_dir / f"{candidate}.json").exists():
                        return candidate
                except (OSError, json.JSONDecodeError, ValueError):
                    pass

            self._atomic_write_json(self._active_file, {"active": "default"})
            return "default"

    def list_profiles(self) -> List[str]:
        """List available profile names sorted alphabetically."""
        with self._lock:
            names = [
                p.stem
                for p in self.profiles_dir.glob("*.json")
                if not p.name.startswith("_")
            ]
            return sorted(names)

    def load(self, name: Optional[str] = None) -> TrackerConfig:
        """Load a profile (defaulting to active) and set it active."""
        with self._lock:
            target = self.sanitize_name(name) if name is not None else self.active_name
            path = self._profile_path(target)
            if not path.exists():
                raise FileNotFoundError(f"Profile {target!r} does not exist")
            data = json.loads(path.read_text(encoding="utf-8"))
            cfg = TrackerConfig.model_validate(data)
            self.active_name = target
            self._atomic_write_json(self._active_file, {"active": target})
            return cfg

    def save(self, config: TrackerConfig, name: Optional[str] = None) -> str:
        """Save configuration to a profile atomically and mark it active."""
        with self._lock:
            target = self.sanitize_name(name) if name is not None else self.active_name
            path = self._profile_path(target)
            self._atomic_write_json(path, config.model_dump())
            self.active_name = target
            self._atomic_write_json(self._active_file, {"active": target})
            return target

    def delete(self, name: str) -> None:
        """Delete a non-default profile."""
        with self._lock:
            target = self.sanitize_name(name)
            if target == "default":
                raise ValueError("Cannot delete the default profile")
            path = self._profile_path(target)
            if not path.exists():
                raise FileNotFoundError(f"Profile {target!r} does not exist")
            path.unlink()
            if self.active_name == target:
                self.active_name = "default"
                self._atomic_write_json(self._active_file, {"active": "default"})
