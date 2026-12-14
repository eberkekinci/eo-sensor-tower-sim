#!/usr/bin/env python3
"""Exercise live OP1 authority, EOM2 tracking and safety in a paced moving_cars run.

Trackers send EOM2 measurements and may request zoom; they never command motor
rates. This probe sends a constant off-centre synthetic pixel against LIVE
Camera 1 capture metadata. The camera turns but the pixel never changes, so the
tower PID keeps turning pan. No appearance tracker or Supervisor truth is used.

Timeline (simulation seconds):
  2-5   fresh measurement per new Camera 1 frame; the first one acquires
        TRACKER automatically (automatic authority policy)
  5     silence: measurement expiry, safety timeout and decay to zero
  7     EOT1 FOV request: Camera 1 to 60 degrees
  8     exactly one measurement with an unsupported bearing (refused)
  11    OP1 STOP: final mode MANUAL

With several towers it probes the tower that carries camera 1, on that tower's
OP1, tracker and gimbal-state ports (its port block).
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import select
import socket
import sys
import time
from types import SimpleNamespace

# Direct maintainer entry point uses this checkout's editable install.
_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(_ROOT)
from eo_runtime.paths import project_root
ROOT = project_root()

import yaml  # noqa: E402

from eo_network import wire  # noqa: E402
from eo_network.config import load_network_config  # noqa: E402
from eo_network.command_source import encode_command_datagram  # noqa: E402
from eo_network.protocols.eot1 import SAFETY_STATE_CODES  # noqa: E402
from eo_operator.protocol import OperatorRequest, decode_status, encode  # noqa: E402
from eo_runtime.host import ignore_udp_connreset  # noqa: E402
from eo_tracking.config import load_tracking_config  # noqa: E402
from eo_tracking.measurement import encode as encode_measurement  # noqa: E402
from eo_tracking.producer import MeasurementProducer  # noqa: E402

#: Left of image centre on the boresight row: positive pan (left), no tilt.
SYNTHETIC_PIXEL = (296.0, 256.0)
UNSUPPORTED_BEARING_DEG = 89.0
TIMEOUT_DECAY = SAFETY_STATE_CODES["timeout_decay"]


def endpoints(port_block: int = 0, root: Path = ROOT) -> dict[str, tuple[str, int]]:
    """The probe's endpoints for the tower in `port_block` (camera metadata is not shifted)."""
    net = yaml.safe_load((root / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    operator = json.loads((root / "config/operator.json").read_text(encoding="utf-8"))
    ports = load_network_config(root).tower_ports(port_block, int(operator["port"]))
    gimbal = ports.telemetry["gimbal_state"]
    return {
        "gimbal_state": (gimbal.host, gimbal.port),
        "cam1_metadata": (net["outbound"]["host"], net["outbound"]["video_metadata"]["cam1"]["port"]),
        "tracker": (net["inbound"]["command_channel"]["bind_host"], ports.command_port),
        "operator": (operator["bind_host"], ports.operator_port),
    }


def probe(output: Path, timeout_s: float, port_block: int = 0, tower: str = "tower_a") -> dict:
    output.mkdir(parents=True, exist_ok=False)
    points = endpoints(port_block)
    telemetry = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    telemetry.bind(points["gimbal_state"])
    metadata_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    metadata_socket.bind(points["cam1_metadata"])
    operator = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ignore_udp_connreset(operator)
    tracker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sockets = (telemetry, metadata_socket, operator)
    producer = MeasurementProducer(load_tracking_config(ROOT))
    # Match the shipped manual console sequence identity; seq=1 is stale if it is running.
    op_seq = time.monotonic_ns()
    # One tracker sequence space covers EOM2 and EOT1 FOV in this fresh run.
    tracker_seq = 0
    tracker_sent = measurements_sent = 0
    next_ping = 0.0
    latest_meta = None
    last_sent_frame = None
    mode_confirmed = False
    fov_sent = bad_sent = stop_sent = False
    modes: set[str] = set()
    rows: list[dict] = []
    start = time.monotonic()
    sim_s = 0.0

    def send_op(verb: str, *args: str) -> None:
        nonlocal op_seq
        op_seq += 1
        operator.sendto(encode(OperatorRequest(op_seq, verb, args)), points["operator"])

    def send_tracker(datagram: bytes) -> None:
        nonlocal tracker_sent
        tracker.sendto(datagram, points["tracker"])
        tracker_sent += 1

    def next_seq() -> int:
        nonlocal tracker_seq
        tracker_seq += 1
        return tracker_seq

    def measurement(meta, **changes):
        m = producer.measure(next_seq(), meta, SYNTHETIC_PIXEL, [], gyro_enabled=False)
        return replace(m, tracking_valid=True, feedforward_valid=False,
                       speed_feedforward_x=0., speed_feedforward_y=0., **changes)

    try:
        while time.monotonic() - start < timeout_s and sim_s < 17.0:
            now = time.monotonic()
            if now >= next_ping:
                send_op("PING")
                next_ping = now + 0.05
            if (2.0 <= sim_s < 5.0 and latest_meta is not None
                    and latest_meta.sequence != last_sent_frame):
                send_tracker(encode_measurement(measurement(latest_meta)))
                last_sent_frame = latest_meta.sequence
                measurements_sent += 1
            if sim_s >= 7.0 and not fov_sent:
                send_tracker(encode_command_datagram(wire.CommandKind.FOV, next_seq(),
                                                     camera_id=1, fov_rad=math.radians(60.0)))
                fov_sent = True
            if sim_s >= 8.0 and not bad_sent and latest_meta is not None:
                send_tracker(encode_measurement(measurement(
                    latest_meta, position_error_x=UNSUPPORTED_BEARING_DEG)))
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
                    continue
                header, payload = wire.decode(data)
                if sock is metadata_socket:
                    if header.message_type != wire.MessageType.CAMERA_METADATA:
                        continue
                    values = wire.decode_camera_metadata(payload)
                    if values["camera_id"] == 1:
                        latest_meta = SimpleNamespace(
                            camera_id=1, sequence=header.seq, sim_time_ns=header.sim_time_ns,
                            horizontal_fov_rad=values["active_fov_rad"])
                elif header.message_type == wire.MessageType.GIMBAL_STATE:
                    sim_s = header.sim_time_ns / 1e9
                    state = wire.decode_gimbal_state(payload)
                    rows.append({"sim_s": sim_s, "seq": header.seq, **state})
    finally:
        for sock in (telemetry, metadata_socket, operator, tracker):
            sock.close()

    if rows:
        with (output / "gimbal_state.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    moving = [row for row in rows if 2.0 <= row["sim_s"] < 5.0]
    decaying = [row for row in rows if 5.0 <= row["sim_s"] < 6.0]
    settled = [row for row in rows if 6.0 <= row["sim_s"] < 7.0]
    zoomed = [row for row in rows if 9.0 <= row["sim_s"] < 10.0]
    peak = max((abs(row["pan_rate_cmd_rad_s"]) for row in moving), default=None)
    pan_change = moving[-1]["pan_position_rad"] - moving[0]["pan_position_rad"] if moving else None
    settled_peak = max((abs(row["pan_rate_cmd_rad_s"]) for row in settled), default=None)
    decay_observed = any(row["safety_state"] == TIMEOUT_DECAY for row in decaying)
    fov_final = math.degrees(zoomed[-1]["active_fov_cam1_rad"]) if zoomed else None
    result = {
        "status": "PASS" if (mode_confirmed and moving and settled and zoomed
                             and peak > 0.1 and pan_change > 0.3
                             and decay_observed and settled_peak < 0.01
                             and abs(zoomed[-1]["active_fov_cam1_rad"] - math.radians(60)) < 0.01
                             and rows[-1]["accepted_commands"] > 0) else "FAIL",
        "tower": tower,
        "input": "EOM2 measurements (synthetic pixel, live Camera 1 metadata)",
        "synthetic_pixel": list(SYNTHETIC_PIXEL),
        "last_sim_s": sim_s, "gimbal_samples": len(rows), "operator_modes": sorted(modes),
        "mode_confirmed": mode_confirmed, "tracker_sent": tracker_sent,
        "measurements_sent": measurements_sent,
        "fov_sent": fov_sent, "bad_sent": bad_sent, "stop_sent": stop_sent,
        "peak_commanded_pan_rate_rad_s": peak,
        "pan_change_rad": pan_change,
        "timeout_decay_observed": decay_observed,
        "settled_peak_commanded_pan_rate_rad_s": settled_peak,
        "fov_cam1_final_deg": fov_final,
        "accepted_commands": rows[-1]["accepted_commands"] if rows else None,
        "rejected_commands_in_motor_safety": rows[-1]["rejected_commands"] if rows else None,
        "note": "Score the injected unsupported bearing through operator_summary.json; "
                "the tower refuses it before the motor safety layer.",
    }
    (output / "control_probe.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timeout", type=float, default=50.0)
    args = parser.parse_args()
    from eo_acquisition.config_loader import ConfigError, camera_tower
    try:
        tower = camera_tower(ROOT, ['cam1'], 'probe_moving_cars_control.py (it measures on cam1)')
    except ConfigError as error:
        raise SystemExit(str(error)) from None
    print(f"probing {tower.name} (port block {tower.port_block})", flush=True)
    result = probe(args.output, args.timeout, tower.port_block, tower.name)
    print(json.dumps(result, indent=2))
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
