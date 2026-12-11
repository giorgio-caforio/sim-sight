"""Simulator output protocols: OpenTrack UDP and FreeTrack 2.0 shared memory."""

from __future__ import annotations

import ctypes
import math
import mmap
import socket
import struct
import threading
from typing import Optional

from tracker.config import OutputConfig


class OpenTrackUdpSender:
    """Sends 6DoF pose packets over non-blocking UDP in OpenTrack format."""

    _PACKET_STRUCT = struct.Struct("<6d")

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 4242,
        enabled: bool = True,
    ) -> None:
        self.host = host
        self.port = port
        self._enabled = enabled
        self._sock: Optional[socket.socket] = None
        if enabled:
            self._ensure_socket()

    @property
    def enabled(self) -> bool:
        """Whether UDP output is currently enabled."""
        return self._enabled

    @property
    def is_open(self) -> bool:
        """Whether the underlying UDP socket is open."""
        return self._sock is not None

    def _ensure_socket(self) -> None:
        if self._sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            self._sock = sock

    def set_enabled(self, enabled: bool) -> None:
        """Enable or disable UDP sending, opening or closing the socket."""
        self._enabled = enabled
        if enabled:
            self._ensure_socket()
        else:
            self.close()

    def update_target(self, host: str, port: int) -> None:
        """Update the destination host and port for outgoing UDP packets."""
        self.host = host
        self.port = port

    def send(
        self,
        x_cm: float,
        y_cm: float,
        z_cm: float,
        yaw_deg: float,
        pitch_deg: float,
        roll_deg: float,
    ) -> None:
        """Pack 6DoF pose as 6 little-endian doubles (48 bytes) and send via UDP."""
        if not self._enabled or self._sock is None:
            return
        packet = self._PACKET_STRUCT.pack(
            x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg
        )
        try:
            self._sock.sendto(packet, (self.host, self.port))
        except (BlockingIOError, OSError):
            # Non-blocking socket drops packets if OS send buffer is full or unreachable.
            pass

    def close(self) -> None:
        """Close the UDP socket if open."""
        if self._sock is not None:
            self._sock.close()
            self._sock = None


class FreeTrackData(ctypes.Structure):
    """Windows FreeTrack 2.0 FT_SharedMem memory layout."""

    _fields_ = [
        ("DataID", ctypes.c_uint32),
        ("CamWidth", ctypes.c_int32),
        ("CamHeight", ctypes.c_int32),
        ("Yaw", ctypes.c_float),
        ("Pitch", ctypes.c_float),
        ("Roll", ctypes.c_float),
        ("X", ctypes.c_float),
        ("Y", ctypes.c_float),
        ("Z", ctypes.c_float),
        ("RawYaw", ctypes.c_float),
        ("RawPitch", ctypes.c_float),
        ("RawRoll", ctypes.c_float),
        ("RawX", ctypes.c_float),
        ("RawY", ctypes.c_float),
        ("RawZ", ctypes.c_float),
        ("X1", ctypes.c_float),
        ("Y1", ctypes.c_float),
        ("X2", ctypes.c_float),
        ("Y2", ctypes.c_float),
        ("X3", ctypes.c_float),
        ("Y3", ctypes.c_float),
        ("X4", ctypes.c_float),
        ("Y4", ctypes.c_float),
    ]


class FreeTrackSharedMemorySender:
    """Writes 6DoF pose data into the Windows FreeTrack 2.0 shared memory region."""

    TAGNAME = "FT_SharedMem"

    def __init__(self, enabled: bool = True, tagname: str = TAGNAME) -> None:
        self._enabled = enabled
        self._tagname = tagname
        self._shm: Optional[mmap.mmap] = None
        self._data_id: int = 0
        self._data = FreeTrackData()

    @property
    def enabled(self) -> bool:
        """Whether FreeTrack shared memory output is currently enabled."""
        return self._enabled

    @property
    def is_open(self) -> bool:
        """Whether the shared memory mapping handle is currently open."""
        return self._shm is not None

    def set_enabled(self, enabled: bool) -> None:
        """Enable or disable shared memory output; closes mapping when disabled."""
        self._enabled = enabled
        if not enabled:
            self.close()

    def _ensure_open(self) -> mmap.mmap:
        if self._shm is None:
            self._shm = mmap.mmap(
                -1,
                ctypes.sizeof(FreeTrackData),
                tagname=self._tagname,
                access=mmap.ACCESS_WRITE,
            )
        return self._shm

    def send(
        self,
        x_cm: float,
        y_cm: float,
        z_cm: float,
        yaw_deg: float,
        pitch_deg: float,
        roll_deg: float,
        cam_width: int = 640,
        cam_height: int = 480,
    ) -> None:
        """Write 6DoF pose (radians and millimeters) to shared memory at offset 0."""
        if not self._enabled:
            return
        shm = self._ensure_open()
        self._data_id = (self._data_id + 1) & 0xFFFFFFFF

        yaw_rad = math.radians(yaw_deg)
        pitch_rad = math.radians(pitch_deg)
        roll_rad = math.radians(roll_deg)
        x_mm = x_cm * 10.0
        y_mm = y_cm * 10.0
        z_mm = z_cm * 10.0

        self._data.DataID = self._data_id
        self._data.CamWidth = cam_width
        self._data.CamHeight = cam_height
        self._data.Yaw = yaw_rad
        self._data.Pitch = pitch_rad
        self._data.Roll = roll_rad
        self._data.X = x_mm
        self._data.Y = y_mm
        self._data.Z = z_mm
        self._data.RawYaw = yaw_rad
        self._data.RawPitch = pitch_rad
        self._data.RawRoll = roll_rad
        self._data.RawX = x_mm
        self._data.RawY = y_mm
        self._data.RawZ = z_mm
        shm.seek(0)
        shm.write(memoryview(self._data))

    def close(self) -> None:
        """Close the shared memory mapping if open."""
        if self._shm is not None:
            self._shm.close()
            self._shm = None


class OutputDispatcher:
    """Coordinates OpenTrack UDP and FreeTrack shared memory senders from config."""

    def __init__(self, config: Optional[OutputConfig] = None) -> None:
        cfg = config if config is not None else OutputConfig()
        self._lock = threading.RLock()
        self._udp_sender = OpenTrackUdpSender(
            host=cfg.opentrack_host,
            port=cfg.opentrack_port,
            enabled=cfg.opentrack_udp_enabled,
        )
        self._shm_sender = FreeTrackSharedMemorySender(
            enabled=cfg.freetrack_shm_enabled,
        )

    @property
    def udp_sender(self) -> OpenTrackUdpSender:
        """Return the managed OpenTrack UDP sender."""
        return self._udp_sender

    @property
    def shm_sender(self) -> FreeTrackSharedMemorySender:
        """Return the managed FreeTrack shared memory sender."""
        return self._shm_sender

    def apply_config(self, cfg: OutputConfig) -> None:
        """Update active output protocols and targets from an OutputConfig."""
        with self._lock:
            self._udp_sender.update_target(cfg.opentrack_host, cfg.opentrack_port)
            self._udp_sender.set_enabled(cfg.opentrack_udp_enabled)
            self._shm_sender.set_enabled(cfg.freetrack_shm_enabled)

    def send_pose(
        self,
        pose_6dof: tuple[float, ...],
        cam_width: int = 640,
        cam_height: int = 480,
    ) -> None:
        """Dispatch a 6DoF pose tuple (x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg)."""
        if len(pose_6dof) != 6:
            raise ValueError(f"Expected 6DoF pose tuple of length 6, got {len(pose_6dof)}")
        x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg = pose_6dof
        with self._lock:
            self._udp_sender.send(x_cm, y_cm, z_cm, yaw_deg, pitch_deg, roll_deg)
            self._shm_sender.send(
                x_cm,
                y_cm,
                z_cm,
                yaw_deg,
                pitch_deg,
                roll_deg,
                cam_width=cam_width,
                cam_height=cam_height,
            )

    def close(self) -> None:
        """Disable and close all managed output senders."""
        with self._lock:
            self._udp_sender.set_enabled(False)
            self._shm_sender.set_enabled(False)
