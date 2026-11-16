#!/usr/bin/env python3
"""Exercise live OP1 authority and EOT1 safety in a paced moving_cars run."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import select
import socket
import sys
import time

# Direct maintainer entry point uses this checkout's editable install.
import sys
_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(_ROOT)
from eo_runtime.paths import project_root
ROOT = project_root()

from eo_network import wire  # noqa: E402
from eo_network.command_source import encode_command_datagram  # noqa: E402
from eo_operator.protocol import OperatorRequest, decode_status, encode  # noqa: E402
from eo_runtime.host import ignore_udp_connreset  # noqa: E402


def probe(output: Path, timeout_s: float) -> dict:
    output.mkdir(parents=True, exist_ok=False)
    telemetry = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    telemetry.bind(("127.0.0.1", 5714))
    operator = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ignore_udp_connreset(operator)
    command = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sockets = (telemetry, operator)
    # Match the shipped manual console sequence identity; seq=1 is stale if it is running.
    op_seq = time.monotonic_ns()
    command_seq = 0
    next_ping = 0.0
    next_mode = 0.0
    next_move = 0.0
    mode_confirmed = False
    fov_sent = bad_sent = stop_sent = False
    modes: set[str] = set()
    rows: list[dict] = []
    start = time.monotonic()
    sim_s = 0.0

    def send_op(verb: str, *args: str) -> None:
        nonlocal op_seq
        op_seq += 1
        operator.sendto(encode(OperatorRequest(op_seq, verb, args)), ("127.0.0.1", 5800))

    def send_command(kind: wire.CommandKind, **fields: float | int) -> None:
        nonlocal command_seq
        command_seq += 1
        command.sendto(encode_command_datagram(kind, command_seq, **fields),
                       ("127.0.0.1", 5820))

    try:
        while time.monotonic() - start < timeout_s and sim_s < 17.0:
            now = time.monotonic()
            if now >= next_ping:
                send_op("PING")
                next_ping = now + 0.05
            if 1.0 <= sim_s < 10.0 and not mode_confirmed and now >= next_mode:
                send_op("MODE", "TRACKER")
                next_mode = now + 0.25
            if mode_confirmed and 2.0 <= sim_s < 5.0 and now >= next_move:
                send_command(wire.CommandKind.MOVE, pan_rate_rad_s=0.35,
                             tilt_rate_rad_s=0.12)
                next_move = now + 0.008
            if mode_confirmed and sim_s >= 7.0 and not fov_sent:
                send_command(wire.CommandKind.FOV, camera_id=1,
                             fov_rad=math.radians(60.0))
                fov_sent = True
            if mode_confirmed and sim_s >= 8.0 and not bad_sent:
                send_command(wire.CommandKind.MOVE, pan_rate_rad_s=99.0)
                bad_sent = True
            if sim_s >= 11.0 and not stop_sent:
                send_op("STOP")
                stop_sent = True
            readable, _, _ = select.select(sockets, (), (), 0.005)
            for sock in readable:
                data, _ = sock.recvfrom(4096)
                if sock is operator:
                    try:
                        status = decode_status(data)
                    except ValueError:
                        continue
                    modes.add(status["mode"])
                    mode_confirmed |= status["mode"] == "TRACKER"
                else:
                    header, payload = wire.decode(data)
                    if header.message_type != wire.MessageType.GIMBAL_STATE:
                        continue
                    sim_s = header.sim_time_ns / 1e9
                    state = wire.decode_gimbal_state(payload)
                    rows.append({"sim_s": sim_s, "seq": header.seq, **state})
    finally:
        for sock in (telemetry, operator, command):
            sock.close()

    if rows:
        with (output / "gimbal_state.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    moving = [row for row in rows if 2.0 <= row["sim_s"] < 5.0]
    settled = [row for row in rows if 6.0 <= row["sim_s"] < 7.0]
    zoomed = [row for row in rows if 9.0 <= row["sim_s"] < 10.0]
    result = {
        "status": "PASS" if (mode_confirmed and moving and settled and zoomed
                             and max(abs(row["pan_rate_cmd_rad_s"]) for row in moving) > 0.1
                             and moving[-1]["pan_position_rad"] - moving[0]["pan_position_rad"] > 0.3
                             and max(abs(row["pan_rate_cmd_rad_s"]) for row in settled) < 0.01
                             and abs(zoomed[-1]["active_fov_cam1_rad"] - math.radians(60)) < 0.01
                             and rows[-1]["accepted_commands"] > 0) else "FAIL",
        "last_sim_s": sim_s, "gimbal_samples": len(rows), "operator_modes": sorted(modes),
        "mode_confirmed": mode_confirmed, "move_sent": command_seq,
        "fov_sent": fov_sent, "bad_sent": bad_sent, "stop_sent": stop_sent,
        "peak_commanded_pan_rate_rad_s": max((abs(row["pan_rate_cmd_rad_s"]) for row in moving), default=None),
        "pan_change_rad": moving[-1]["pan_position_rad"] - moving[0]["pan_position_rad"] if moving else None,
        "settled_peak_commanded_pan_rate_rad_s": max((abs(row["pan_rate_cmd_rad_s"]) for row in settled), default=None),
        "fov_cam1_final_deg": math.degrees(zoomed[-1]["active_fov_cam1_rad"]) if zoomed else None,
        "accepted_commands": rows[-1]["accepted_commands"] if rows else None,
        "rejected_commands_in_motor_safety": rows[-1]["rejected_commands"] if rows else None,
        "note": "Score the injected invalid rate through operator_summary.json; the operator refuses it before the motor safety report.",
    }
    (output / "control_probe.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timeout", type=float, default=50.0)
    args = parser.parse_args()
    result = probe(args.output, args.timeout)
    print(json.dumps(result, indent=2))
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
