"""Tests for OpenTrack UDP and FreeTrack shared memory output senders."""

from __future__ import annotations

import ctypes
import math
import mmap
import socket
import struct
from typing import List, Tuple

import pytest

from tracker.config import OutputConfig
from tracker.outputs import (
    FreeTrackData,
    FreeTrackSharedMemorySender,
    OpenTrackUdpSender,
    OutputDispatcher,
)


class _SpySocket:
    """In-memory UDP socket stub used when the OS sandbox blocks loopback UDP."""

    def __init__(self) -> None:
        self.sent: List[Tuple[bytes, Tuple[str, int]]] = []
        self.closed = False

    def sendto(self, data: bytes, addr: Tuple[str, int]) -> int:
        self.sent.append((data, addr))
        return len(data)

    def close(self) -> None:
        self.closed = True


def _loopback_udp_works() -> bool:
    """Return True if UDP loopback on 127.0.0.1 is permitted in this environment."""
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(0.1)
        port = rx.getsockname()[1]
        tx.sendto(b"ping", ("127.0.0.1", port))
        data, _ = rx.recvfrom(16)
        return data == b"ping"
    except OSError:
        return False
    finally:
        tx.close()
        rx.close()


def _read_freetrack_shm(reader: mmap.mmap) -> FreeTrackData:
    """Read and deserialize a FreeTrackData struct from offset 0."""
    reader.seek(0)
    raw = reader.read(ctypes.sizeof(FreeTrackData))
    return FreeTrackData.from_buffer_copy(raw)


def test_opentrack_udp_sender_sends_48_byte_packet() -> None:
    """OpenTrackUdpSender packs 6 doubles (<6d, 48 bytes) and sends over UDP."""
    use_real_udp = _loopback_udp_works()
    rx_sock: socket.socket | None = None
    spy: _SpySocket | None = None

    if use_real_udp:
        rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx_sock.bind(("127.0.0.1", 0))
        rx_sock.settimeout(0.5)
        port = rx_sock.getsockname()[1]
    else:
        port = 4242

    sender = OpenTrackUdpSender(host="127.0.0.1", port=port)
    try:
        assert sender.is_open
        if not use_real_udp:
            if sender._sock is not None:
                sender._sock.close()
            spy = _SpySocket()
            sender._sock = spy  # type: ignore[assignment]

        pose = (1.5, -2.25, 10.0, 22.5, -11.25, 4.75)
        sender.send(*pose)

        if use_real_udp and rx_sock is not None:
            packet, _ = rx_sock.recvfrom(1024)
        else:
            assert spy is not None and len(spy.sent) == 1
            packet, addr = spy.sent[0]
            assert addr == ("127.0.0.1", port)

        assert len(packet) == 48
        assert struct.unpack("<6d", packet) == pytest.approx(pose)

        # Verify update_target switches destination port.
        if use_real_udp:
            rx_sock_2 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                rx_sock_2.bind(("127.0.0.1", 0))
                rx_sock_2.settimeout(0.5)
                port_2 = rx_sock_2.getsockname()[1]
                sender.update_target("127.0.0.1", port_2)
                pose_2 = (-3.0, 4.0, -5.0, 15.0, 6.0, -2.0)
                sender.send(*pose_2)
                packet_2, _ = rx_sock_2.recvfrom(1024)
                assert len(packet_2) == 48
                assert struct.unpack("<6d", packet_2) == pytest.approx(pose_2)
            finally:
                rx_sock_2.close()
        else:
            sender.update_target("127.0.0.1", 5555)
            pose_2 = (-3.0, 4.0, -5.0, 15.0, 6.0, -2.0)
            sender.send(*pose_2)
            assert spy is not None and len(spy.sent) == 2
            packet_2, addr_2 = spy.sent[1]
            assert addr_2 == ("127.0.0.1", 5555)
            assert len(packet_2) == 48
            assert struct.unpack("<6d", packet_2) == pytest.approx(pose_2)
    finally:
        sender.close()
        if rx_sock is not None:
            rx_sock.close()

    assert not sender.is_open


def test_freetrack_shm_sender_writes_radians_and_millimeters() -> None:
    """FreeTrackSharedMemorySender writes DataID, radians, and mm to FT_SharedMem."""
    sender = FreeTrackSharedMemorySender(enabled=True)
    reader: mmap.mmap | None = None
    try:
        assert not sender.is_open

        sender.send(
            x_cm=2.5,
            y_cm=-1.2,
            z_cm=15.0,
            yaw_deg=30.0,
            pitch_deg=-15.0,
            roll_deg=5.0,
            cam_width=1280,
            cam_height=720,
        )
        assert sender.is_open

        reader = mmap.mmap(
            -1,
            ctypes.sizeof(FreeTrackData),
            tagname="FT_SharedMem",
            access=mmap.ACCESS_READ,
        )
        data = _read_freetrack_shm(reader)
        assert data.DataID == 1
        assert data.CamWidth == 1280
        assert data.CamHeight == 720
        assert data.Yaw == pytest.approx(math.radians(30.0), rel=1e-6)
        assert data.Pitch == pytest.approx(math.radians(-15.0), rel=1e-6)
        assert data.Roll == pytest.approx(math.radians(5.0), rel=1e-6)
        assert data.X == pytest.approx(25.0, rel=1e-6)
        assert data.Y == pytest.approx(-12.0, rel=1e-6)
        assert data.Z == pytest.approx(150.0, rel=1e-6)

        sender.send(
            x_cm=-4.0,
            y_cm=0.5,
            z_cm=8.0,
            yaw_deg=-45.0,
            pitch_deg=10.0,
            roll_deg=-3.0,
        )
        data_2 = _read_freetrack_shm(reader)
        assert data_2.DataID == 2
        assert data_2.CamWidth == 640
        assert data_2.CamHeight == 480
        assert data_2.Yaw == pytest.approx(math.radians(-45.0), rel=1e-6)
        assert data_2.Pitch == pytest.approx(math.radians(10.0), rel=1e-6)
        assert data_2.Roll == pytest.approx(math.radians(-3.0), rel=1e-6)
        assert data_2.X == pytest.approx(-40.0, rel=1e-6)
        assert data_2.Y == pytest.approx(5.0, rel=1e-6)
        assert data_2.Z == pytest.approx(80.0, rel=1e-6)
    finally:
        if reader is not None:
            reader.close()
        sender.close()

    assert not sender.is_open


def test_output_dispatcher_toggles_protocols_and_closes() -> None:
    """OutputDispatcher toggles UDP and FreeTrack SHM via OutputConfig and cleans up."""
    use_real_udp = _loopback_udp_works()
    rx_sock: socket.socket | None = None
    spy: _SpySocket | None = None

    if use_real_udp:
        rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx_sock.bind(("127.0.0.1", 0))
        rx_sock.settimeout(0.2)
        port = rx_sock.getsockname()[1]
    else:
        port = 4242

    cfg_udp_only = OutputConfig(
        opentrack_udp_enabled=True,
        opentrack_host="127.0.0.1",
        opentrack_port=port,
        freetrack_shm_enabled=False,
    )
    dispatcher = OutputDispatcher(cfg_udp_only)
    reader: mmap.mmap | None = None
    try:
        assert dispatcher.udp_sender.is_open
        assert not dispatcher.shm_sender.is_open

        if not use_real_udp:
            if dispatcher.udp_sender._sock is not None:
                dispatcher.udp_sender._sock.close()
            spy = _SpySocket()
            dispatcher.udp_sender._sock = spy  # type: ignore[assignment]

        pose_1 = (1.0, 2.0, 3.0, 10.0, -5.0, 2.5)
        dispatcher.send_pose(pose_1)

        if use_real_udp and rx_sock is not None:
            packet, _ = rx_sock.recvfrom(1024)
        else:
            assert spy is not None and len(spy.sent) == 1
            packet = spy.sent[0][0]
        assert struct.unpack("<6d", packet) == pytest.approx(pose_1)
        assert not dispatcher.shm_sender.is_open

        # Switch off UDP and enable FreeTrack SHM.
        cfg_shm_only = OutputConfig(
            opentrack_udp_enabled=False,
            opentrack_host="127.0.0.1",
            opentrack_port=port,
            freetrack_shm_enabled=True,
        )
        dispatcher.apply_config(cfg_shm_only)
        assert not dispatcher.udp_sender.is_open
        assert not dispatcher.shm_sender.is_open

        pose_2 = (4.0, -2.0, 6.0, 20.0, 12.0, -8.0)
        dispatcher.send_pose(pose_2, cam_width=800, cam_height=600)

        if use_real_udp and rx_sock is not None:
            with pytest.raises(socket.timeout):
                rx_sock.recvfrom(1024)

        assert dispatcher.shm_sender.is_open
        reader = mmap.mmap(
            -1,
            ctypes.sizeof(FreeTrackData),
            tagname="FT_SharedMem",
            access=mmap.ACCESS_READ,
        )
        shm_data = _read_freetrack_shm(reader)
        assert shm_data.DataID == 1
        assert shm_data.CamWidth == 800
        assert shm_data.CamHeight == 600
        assert shm_data.X == pytest.approx(40.0, rel=1e-6)
        assert shm_data.Yaw == pytest.approx(math.radians(20.0), rel=1e-6)

        # Enable both protocols at once.
        cfg_both = OutputConfig(
            opentrack_udp_enabled=True,
            opentrack_host="127.0.0.1",
            opentrack_port=port,
            freetrack_shm_enabled=True,
        )
        dispatcher.apply_config(cfg_both)
        if not use_real_udp:
            if dispatcher.udp_sender._sock is not None:
                dispatcher.udp_sender._sock.close()
            spy = _SpySocket()
            dispatcher.udp_sender._sock = spy  # type: ignore[assignment]

        pose_3 = (-1.5, 0.5, 2.5, -12.0, 4.0, 1.0)
        dispatcher.send_pose(pose_3)

        if use_real_udp and rx_sock is not None:
            packet_3, _ = rx_sock.recvfrom(1024)
        else:
            assert spy is not None and len(spy.sent) == 1
            packet_3 = spy.sent[0][0]
        assert struct.unpack("<6d", packet_3) == pytest.approx(pose_3)
        shm_data_3 = _read_freetrack_shm(reader)
        assert shm_data_3.DataID == 2
    finally:
        if reader is not None:
            reader.close()
        dispatcher.close()
        if rx_sock is not None:
            rx_sock.close()

    assert not dispatcher.udp_sender.is_open
    assert not dispatcher.shm_sender.is_open
