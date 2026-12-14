#!/usr/bin/env python3
'''EOT1 FOV requests and refusal probes for the EO sensor tower's tracker port.

Trackers send EOM2 measurements and may request zoom with EOT1 FOV. They never
command motor rates: the tower refuses EOT1 MOVE, CENTER and STOP on this port.
'''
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
# Observed exactly that way with the retired rate subcommands: a run reached
# seq 1488 and the next invocation was refused. The refusal was correct; the
# client was wrong.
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



def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--reset-sequence", action="store_true",
        help="restart the command sequence at 1. Only correct when the simulation has "
             "also restarted; otherwise the safety layer refuses the commands as stale.")
    sub = parser.add_subparsers(dest="action", required=True)

    fov = sub.add_parser("fov", help="select an FOV preset on Camera 1 or 2")
    fov.add_argument("--camera", type=int, required=True, choices=(1, 2, 3))
    fov.add_argument("--degrees", type=float, required=True)

    bad = sub.add_parser(
        "inject-bad",
        help="emit malformed datagrams, refused motion commands and invalid FOV requests")
    bad.add_argument("--count", type=int, default=1, help="repetitions of the full set")

    arguments = parser.parse_args()
    client = Client(reset_sequence=getattr(arguments, "reset_sequence", False))
    print(f"sending to {client.host}:{client.port} from seq {client.start_seq}")

    if arguments.action == "fov":
        client.command(wire.CommandKind.FOV, camera_id=arguments.camera,
                       fov_rad=math.radians(arguments.degrees))
        print(f"FOV camera {arguments.camera} -> {arguments.degrees} deg. A value that is not one "
              f"of the camera's presets, or a camera with a fixed FOV, must be REFUSED.")

    elif arguments.action == "inject-bad":
        # Each entry names what the receiving side must do with it. Framing
        # failures are refused by eo_network.wire; motion commands are refused
        # as wrong_profile; invalid FOV requests are refused by validation.
        print("injecting malformed datagrams, motion commands and invalid FOV requests:")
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
            motion = [
                ("MOVE", wire.CommandKind.MOVE, dict(pan_rate_rad_s=0.1)),
                ("CENTER", wire.CommandKind.CENTER, {}),
                ("STOP", wire.CommandKind.STOP, {}),
            ]
            for label, kind, fields in motion:
                client.command(kind, **fields)
                print(f"  wrong_profile refusal expected: EOT1 {label} (trackers never command motion)")
            client.command(wire.CommandKind.FOV, camera_id=3, fov_rad=math.radians(7.0))
            print("  safety refusal expected: 7 deg is not one of camera 3's presets")
            client.command(wire.CommandKind.FOV, camera_id=9,
                           fov_rad=math.radians(60.0))
            print("  safety refusal expected: unknown camera id 9")
            time.sleep(0.05)

    print(f"{client.sent} datagrams sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
