#!/usr/bin/env python3
'External command sender for the EO sensor tower.'
from __future__ import annotations

import argparse
import math
import socket
import sys
import tempfile
import time
from pathlib import Path

from eo_runtime.paths import project_root
PROJECT_ROOT = project_root()

import yaml  # noqa: E402

from eo_network import wire  # noqa: E402
from eo_network.command_source import encode_command_datagram  # noqa: E402

#: Commands are sent at the baseline step rate so the safety layer always has a
#: fresh one. Sending slower than the freshness timeout is what triggers decay.
DEFAULT_RATE_HZ = 125.0


def endpoint() -> tuple[str, int]:
    document = yaml.safe_load((PROJECT_ROOT / "config" / "network.yaml").read_text(encoding="utf-8"))
    channel = document["network"]["inbound"]["command_channel"]
    return channel["bind_host"], channel["port"]


#: The command sequence number persists across invocations of this script.
#
# It has to. The gimbal command stream is latest-valid-wins with a monotonic

# newer than the last accepted one. A real tracker is a single long-lived process
# with a running counter, so this is not a problem it has. This CLI is many short
# processes, and without persistence the second invocation restarts at 1 and is
# correctly refused as `stale_seq`.
#
# Observed exactly that way: a `sweep` run reached seq 1488, and the `center`
# that followed it was refused. The refusal was correct; the client was wrong.
SEQ_STATE = Path(tempfile.gettempdir()) / f"eo_net_command_seq_{PROJECT_ROOT.name}"


class Client:
    def __init__(self, reset_sequence: bool = False) -> None:
        self.host, self.port = endpoint()
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 1 if reset_sequence else self._load_sequence()
        self.start_seq = self.seq
        self.sent = 0

    @staticmethod
    def _load_sequence() -> int:
        try:
            return max(1, int(SEQ_STATE.read_text(encoding="utf-8").strip()) + 1)
        except (OSError, ValueError):
            return 1

    def _save_sequence(self) -> None:
        try:
            SEQ_STATE.write_text(str(self.seq), encoding="utf-8")
        except OSError as error:              # never fail a run over a cache file
            print(f"warning: could not persist the command sequence: {error}")

    def send(self, datagram: bytes) -> None:
        self.socket.sendto(datagram, (self.host, self.port))
        self.sent += 1

    def command(self, kind: wire.CommandKind, **fields: float | int) -> None:
        self.send(encode_command_datagram(kind, self.seq, **fields))
        self.seq += 1
        self._save_sequence()

    def hold(self, pan: float, tilt: float, duration_s: float,
             rate_hz: float = DEFAULT_RATE_HZ) -> None:
        """Emit MOVE at `rate_hz` for `duration_s`."""
        period = 1.0 / rate_hz
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            self.command(wire.CommandKind.MOVE, pan_rate_rad_s=pan, tilt_rate_rad_s=tilt)
            time.sleep(period)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--reset-sequence", action="store_true",
        help="restart the command sequence at 1. Only correct when the simulation has "
             "also restarted; otherwise the safety layer refuses the commands as stale.")
    sub = parser.add_subparsers(dest="action", required=True)

    move = sub.add_parser("move", help="hold a pan/tilt rate")
    move.add_argument("--pan", type=float, default=0.0, help="pan rate, rad/s")
    move.add_argument("--tilt", type=float, default=0.0, help="tilt rate, rad/s")
    move.add_argument("--duration", type=float, default=5.0)
    move.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ)

    sweep = sub.add_parser(
        "sweep", help="exercise pan +, pan -, tilt +, tilt -, with pauses")
    sweep.add_argument("--rate", type=float, default=0.35, help="commanded rate magnitude")
    sweep.add_argument("--leg", type=float, default=3.0, help="seconds per leg")

    sub.add_parser("center", help="one CENTER command")
    sub.add_parser("stop", help="one STOP command")

    fov = sub.add_parser("fov", help="select an FOV preset on Camera 1 or 2")
    fov.add_argument("--camera", type=int, required=True, choices=(1, 2, 3))
    fov.add_argument("--degrees", type=float, required=True)

    bad = sub.add_parser(
        "inject-bad",
        help="emit malformed and out-of-range commands the safety layer must refuse")
    bad.add_argument("--count", type=int, default=1, help="repetitions of the full set")

    arguments = parser.parse_args()
    client = Client(reset_sequence=getattr(arguments, "reset_sequence", False))
    print(f"sending to {client.host}:{client.port} from seq {client.start_seq}")

    if arguments.action == "move":
        print(f"MOVE pan={arguments.pan} tilt={arguments.tilt} rad/s for "
              f"{arguments.duration} s at {arguments.rate} Hz")
        client.hold(arguments.pan, arguments.tilt, arguments.duration, arguments.rate)
        print("commands stopped; the head must now DECAY to a stop, not halt instantly")

    elif arguments.action == "sweep":
        rate, leg = arguments.rate, arguments.leg
        legs = (
            ("pan +  (head should turn LEFT, toward +yaw)", rate, 0.0),
            ("pan -  (head should turn RIGHT)", -rate, 0.0),
            ("tilt + (head should tilt DOWN)", 0.0, rate),
            ("tilt - (head should tilt UP)", 0.0, -rate),
        )
        for label, pan, tilt in legs:
            print(f"  {leg:.0f} s: {label}")
            client.hold(pan, tilt, leg)
            print("        pausing 2 s -- watch the head decay to a stop")
            time.sleep(2.0)

    elif arguments.action == "center":
        client.command(wire.CommandKind.CENTER)
        print("CENTER sent; the head must slew under control to boresight-forward "
              "and horizontal, then stop")

    elif arguments.action == "stop":
        client.command(wire.CommandKind.STOP)
        print("STOP sent; commanded rate becomes zero")

    elif arguments.action == "fov":
        client.command(wire.CommandKind.FOV, camera_id=arguments.camera,
                       fov_rad=math.radians(arguments.degrees))
        print(f"FOV camera {arguments.camera} -> {arguments.degrees} deg. Camera 3 is fixed "
              f"for a whole run and must be REFUSED if you selected it.")

    elif arguments.action == "inject-bad":
        # Each entry names what the receiving side must do with it. Framing
        # failures are refused by eo_network.wire; semantic failures reach the
        # safety layer and are refused there.
        print("injecting malformed and out-of-range commands:")
        for _ in range(arguments.count):
            probes = [
                ("truncated datagram", b"EOT1\x01\x10"),
                ("bad magic", b"XXXX" + encode_command_datagram(
                    wire.CommandKind.STOP, client.seq)[4:]),
                ("corrupted CRC", bytes(
                    b ^ 0xFF if i == 40 else b for i, b in enumerate(
                        encode_command_datagram(wire.CommandKind.MOVE, client.seq,
                                                pan_rate_rad_s=0.2)))),
                ("unknown opcode", wire.encode(
                    wire.MessageType.COMMAND, client.seq, 0, 0,
                    b"\x7f\x00\x00\x00" + bytes(24))),
                ("wrong message type", wire.encode(
                    wire.MessageType.LRF_RANGE, client.seq, 0, 0, wire.encode_lrf(1.0, True))),
            ]
            for label, datagram in probes:
                client.send(datagram)
                print(f"  framing refusal expected: {label}")
            semantic = [
                ("NaN pan rate", dict(pan_rate_rad_s=float("nan"))),
                ("infinite pan rate", dict(pan_rate_rad_s=float("inf"))),
                ("pan rate far out of range", dict(pan_rate_rad_s=99.0)),
                ("tilt rate far out of range", dict(tilt_rate_rad_s=-99.0)),
            ]
            for label, fields in semantic:
                client.command(wire.CommandKind.MOVE, **fields)
                print(f"  safety refusal expected: {label}")
            client.command(wire.CommandKind.FOV, camera_id=3, fov_rad=math.radians(8.0))
            print("  safety refusal expected: Camera 3 FOV is fixed for the run")
            client.command(wire.CommandKind.FOV, camera_id=9,
                           fov_rad=math.radians(60.0))
            print("  safety refusal expected: unknown camera id 9")
            time.sleep(0.05)

    print(f"{client.sent} datagrams sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
