"""CLI entrypoint for launching SimSight Head + Eye Tracker with Uvicorn."""

from __future__ import annotations

import argparse
import socket
import threading
import time
import webbrowser

import uvicorn

from tracker.engine import TrackingEngine
from tracker.server import create_app


def _detect_lan_ip() -> str:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="simsight",
        description="SimSight 6DoF Head + Eye Tracker per Simulatori di Guida",
    )
    parser.add_argument("--host", default="127.0.0.1", help="Host bind address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8420, help="HTTP/WS port (default: 8420)")
    parser.add_argument(
        "--lan",
        action="store_true",
        help="Expose Web UI on 0.0.0.0 so smartphone/tablet on the rig can connect over LAN",
    )
    parser.add_argument(
        "--no-browser",
        action="store_true",
        help="Run headless without automatically opening a browser tab",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = parse_args(argv)
    host = "0.0.0.0" if args.lan else args.host
    local_url = f"http://127.0.0.1:{args.port}"

    print("=" * 60)
    print(" SimSight Head + Eye Tracker (Python + FastAPI/Uvicorn)")
    print(f" Web UI locale : {local_url}")
    if args.lan:
        lan_ip = _detect_lan_ip()
        print(f" Web UI Rig LAN: http://{lan_ip}:{args.port}")
    print(" Suggerimento  : chiudi la scheda browser in gara per 0% carico UI")
    print("=" * 60)

    if not args.no_browser:
        def _open_later() -> None:
            time.sleep(1.1)
            webbrowser.open(local_url)

        threading.Thread(target=_open_later, daemon=True).start()

    engine = TrackingEngine(use_hardware=True)
    app = create_app(engine, manage_lifespan=True)
    uvicorn.run(app, host=host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
