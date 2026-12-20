#!/usr/bin/env python3
'Discrete terminal nudges over the independent EO operator port.'
from __future__ import annotations
import argparse
import socket
import sys
import time
from pathlib import Path

from eo_runtime.host import enable_ansi_console, ignore_udp_connreset
from eo_runtime.paths import project_root
ROOT = project_root()
from eo_operator.config import load_operator_config
from eo_operator.protocol import OperatorRequest, load_operator_codec
from manual_control.status_display import TerminalDisplay
from manual_control.terminal_keys import Key, KeyReader

GIMBAL_KEYS = {"LEFT": ("pan", "1"), "RIGHT": ("pan", "-1"),
               "UP": ("tilt", "-1"), "DOWN": ("tilt", "1"),
               "j": ("pan", "1"), "l": ("pan", "-1"),
               "i": ("tilt", "-1"), "k": ("tilt", "1")}
DRIVE_KEYS = {"w": ("throttle", "1"), "s": ("throttle", "-1"),
              "a": ("turn", "1"), "d": ("turn", "-1")}

class Console:
    def __init__(self, host: str, port: int, clock=time.monotonic, codec=None) -> None:
        if host != "127.0.0.1" or not 1 <= port <= 65535:
            raise ValueError("manual console requires 127.0.0.1 and port 1..65535")
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        ignore_udp_connreset(self.socket)  # scene not running yet must not raise on Windows
        self.socket.setblocking(False)
        self.address, self.clock = (host, port), clock
        self.codec = codec or load_operator_codec("op1")
        # Sequence identity only; NOT a sample/command timestamp. Local
        # monotonic_ns permits restart on the same host without replay.
        self.seq = time.monotonic_ns()
        self.camera = 1
        self.status: dict = {}
        self.last_status_wall: float | None = None
        self.local_notice: str | None = None

    def send(self, verb: str, *args: str) -> None:
        self.seq += 1
        self.socket.sendto(
            self.codec.encode_request(OperatorRequest(self.seq, verb, args)), self.address)

    def on_key(self, key: Key) -> bool:
        name = key.name
        tier = "fast" if key.shift else "fine"
        if name in GIMBAL_KEYS:
            self.send("NUDGE", *GIMBAL_KEYS[name], tier)
        elif name in DRIVE_KEYS:
            self.send("DRIVE", *DRIVE_KEYS[name], tier)
        elif name in ("m", "t"):
            self.send("MODE", "MANUAL" if name == "m" else "TRACKER")
        elif name in (" ", "ESC", "q"):
            self.send("STOP")
        elif name in ("c", "5", "x", "r"):
            self.send({"c": "CENTER", "5": "FREEZE", "x": "HALT", "r": "OFFSET_RESET"}[name])
        elif name in ("1", "2", "3"):
            self.camera = int(name)
        elif name in ("+", "=", "-", "_"):
            self.send("ZOOM", str(self.camera), "1" if name in ("+", "=") else "-1")
        elif name == "h":
            self.local_notice = "key reference remains in the stationary information region"
        return name != "q"

    def receive_status(self) -> None:
        for _ in range(64):
            try:
                data, peer = self.socket.recvfrom(4096)
            except BlockingIOError:
                return
            if peer != self.address:
                continue
            try:
                status = self.codec.decode_status(data)
            except (ValueError, UnicodeError):
                continue
            self.status = status
            self.last_status_wall = self.clock()

    def feedback_connected(self, timeout_s: float) -> bool:
        return (self.last_status_wall is not None
                and self.clock() - self.last_status_wall <= timeout_s)

def main() -> int:
    config = load_operator_config(ROOT)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=config.bind_host)
    parser.add_argument("--port", type=int, default=config.port)
    args = parser.parse_args()
    console = Console(args.host, args.port, codec=load_operator_codec(config.codec))
    enable_ansi_console()  # VT escapes on legacy Windows consoles; no-op elsewhere
    display = TerminalDisplay(
        f"{args.host}:{args.port}",
        refresh_hz=config.display_refresh_hz,
        non_tty_interval_s=config.non_tty_status_interval_s,
    )
    display.start()
    next_ping = console.clock()
    try:
        with KeyReader() as reader:
            while True:
                now = console.clock()
                if now >= next_ping:
                    console.send("PING")
                    next_ping = now + 1 / config.heartbeat_hz
                    console.receive_status()
                    display.update(
                        console.status,
                        connected=console.feedback_connected(config.status_timeout_s),
                        zoom_camera=console.camera,
                    )
                key = reader.read(max(0.0, next_ping - console.clock()))
                if key is not None:
                    keep_running = console.on_key(key)
                    if console.local_notice:
                        display.note("info", console.local_notice)
                        console.local_notice = None
                        display.update(
                            console.status,
                            connected=console.feedback_connected(config.status_timeout_s),
                            zoom_camera=console.camera,
                            force=True,
                        )
                    if not keep_running:
                        break
    except KeyboardInterrupt:
        pass
    finally:
        try:
            console.send("STOP")
        finally:
            console.socket.close()
        display.close()
        print("All-stop requested. Command-loss protection also applies.")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
