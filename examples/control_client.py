#!/usr/bin/env python3
"""Finite synthetic-input demonstration of authority, refusals and safe stopping.

Measurements use a manually supplied pixel location and LIVE capture metadata.
They do not follow an object. No Supervisor truth or appearance tracker is used.
"""
from __future__ import annotations
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import socket
import time
from types import SimpleNamespace
import yaml

from client_common import ROOT, UdpInputs, OperatorPeer, wire
from eo_network.command_source import encode_command_datagram
from eo_network.protocols.example_timestamped import encode_rate_command
from eo_operator.protocol import OperatorRequest, encode as encode_op
from eo_tracking.config import load_tracking_config
from eo_tracking.measurement import encode as encode_measurement
from eo_tracking.producer import MeasurementProducer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("measurements", "rates", "custom-rates"), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=65)
    parser.add_argument("--slow", action="store_true", help="Stretch phases threefold for GUI inspection")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    net = yaml.safe_load((ROOT / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    op_cfg = json.loads((ROOT / "config/operator.json").read_text(encoding="utf-8"))
    endpoint = net["inbound"]["command_channel"]
    destination = (endpoint["bind_host"], endpoint["port"])
    peer = OperatorPeer((op_cfg["bind_host"], op_cfg["port"]))
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sender.setblocking(False)
    inputs = None
    seq = time.monotonic_ns()
    producer = MeasurementProducer(load_tracking_config(ROOT))
    metadata = {}
    previous_meta = None
    last_packet = None
    stale_meta = None
    statuses, events = [], []
    sent = set()
    anchor = None
    next_ping = next_send = 0.
    scale = 3 if args.slow else 1
    last_phase = None

    def op(verb, *fields):
        peer.send(verb, *fields)
        events.append(dict(t=t, action="OP1 " + verb, args=fields))

    def transmit(data, label):
        sender.sendto(data, destination)
        events.append(dict(t=t, action=label, bytes=len(data)))

    def measurement(meta, valid=True):
        nonlocal seq
        seq += 1
        # Manual pixels right/down of center: positive image angles.
        m = producer.measure(seq, meta, (328., 260.), [], gyro_enabled=False)
        return replace(m, tracking_valid=valid, feedforward_valid=False,
                       speed_feedforward_x=0., speed_feedforward_y=0.)

    def rate(pan=.10, tilt=.04):
        nonlocal seq
        seq += 1
        if args.mode == "custom-rates":
            return encode_rate_command(seq, pan, tilt)
        return encode_command_datagram(wire.CommandKind.MOVE, seq, pan_rate_rad_s=pan, tilt_rate_rad_s=tilt)

    def next_sequence():
        nonlocal seq
        seq += 1
        return seq

    def once(name, at, action):
        if t >= at and name not in sent:
            action()
            sent.add(name)

    def fresh(valid=True, camera=1):
        nonlocal previous_meta, last_packet
        if args.mode == "measurements":
            meta = metadata.get(camera)
            if meta is None or (camera, meta.sequence) == previous_meta:
                return
            previous_meta = (camera, meta.sequence)
            last_packet = encode_measurement(measurement(meta, valid))
        else:
            last_packet = rate()
        transmit(last_packet, "fresh measurement" if args.mode == "measurements" else "fresh rate")

    def reject_future():
        if args.mode == "measurements":
            m = measurement(metadata[1])
            transmit(encode_measurement(replace(m, sim_time_ns=m.sim_time_ns + 1_000_000_000)), "future capture")
        else:
            transmit(rate(99., 0.), "out of range")

    def reject_invalid():
        if args.mode == "measurements":
            transmit(encode_measurement(replace(measurement(metadata[1]), position_error_x=89.)), "unsupported bearing")
        else:
            transmit(rate(float("nan"), 0.), "nonfinite rate")

    t = 0.
    error = None
    try:
        points = {"gimbal_state": (net["outbound"]["host"], net["outbound"]["telemetry"]["gimbal_state"]["port"])}
        if args.mode == "measurements":
            points.update({str(i): (net["outbound"]["host"], net["outbound"]["video_metadata"][name]["port"]) for i, name in enumerate(("cam1_rgb", "cam2_mono", "cam3_mono"), 1)})
        inputs = UdpInputs(points)
        print("READY: start the matching rig now; synthetic input, no target tracking", flush=True)
        deadline = time.monotonic() + args.timeout
        gimbal = None
        while time.monotonic() < deadline:
            wall = time.monotonic()
            if wall >= next_ping:
                peer.send("PING")
                next_ping = wall + .04
            status = peer.poll()
            for name, data in inputs.read():
                h, payload = wire.decode(data)
                if name == "gimbal_state":
                    gimbal = wire.decode_gimbal_state(payload)
                else:
                    values = wire.decode_camera_metadata(payload)
                    camera = int(name)
                    if h.message_type != wire.MessageType.CAMERA_METADATA or values["camera_id"] != camera or values["ssrc"] != net["rtp"]["ssrc"][("cam1_rgb", "cam2_mono", "cam3_mono")[camera-1]]:
                        raise ValueError("wrong camera metadata identity")
                    metadata[camera] = SimpleNamespace(camera_id=camera, sequence=h.seq, sim_time_ns=h.sim_time_ns, horizontal_fov_rad=values["active_fov_rad"])
            if status is None or gimbal is None or (args.mode == "measurements" and len(metadata) != 3):
                continue
            if anchor is None:
                identity = status.get("identity", {}).get("profile", "")
                expected_mode = "measurements" if args.mode == "measurements" else "rates"
                if expected_mode + " input" not in identity:
                    raise ValueError("rig input mode disagrees with --mode")
                anchor = status["sim_time_s"]
                op("MODE", "MANUAL")
            t = (status["sim_time_s"] - anchor) / scale
            if not statuses or statuses[-1]["status"]["sim_time_s"] != status["sim_time_s"]:
                statuses.append(dict(t=t, status=status, gimbal=dict(gimbal)))
            phase = ("Manual refusal" if t < 1 else "acquire authority" if t < 1.5 else
                     "motion" if t < 3 else "refusals and silence/decay" if t < 4.5 else
                     "resume on camera 2" if t < 5.4 else "clear/loss" if t < 6 else
                     "STOP barrier" if t < 7.2 else "explicit Tracker resume" if t < 9 else "final STOP")
            if phase != last_phase:
                print(f"{t:5.2f}: {phase}; mode={status['mode']}", flush=True)
                last_phase = phase
            if wall >= next_send:
                next_send = wall + .04
                if .2 <= t < .8 or 1.5 <= t < 3 or 4.5 <= t < 5.3 or 6.3 <= t < 7 or 7.5 <= t < 8.7:
                    fresh(camera=2 if 4.5 <= t < 5.3 else 1)
            if args.mode == "measurements":
                once("clear_initial", 1., lambda: fresh(False))
                if 3.3 <= t < 3.5 and stale_meta is None:
                    stale_meta = metadata[1]
                once("stale", 3.9, lambda: transmit(encode_measurement(measurement(stale_meta)), "stale capture"))
                once("clear", 5.4, lambda: fresh(False, camera=2))
            else:
                once("grant", 1., lambda: op("MODE", "TRACKER"))
                if args.mode == "rates":
                    once("rate_stop", 5.4, lambda: transmit(encode_command_datagram(wire.CommandKind.STOP, next_sequence()), "EOT1 STOP"))
            # Commands are separated in simulation time so warning replies can be observed.
            once("replay", 3., lambda: transmit(last_packet, "replay identical packet"))
            once("future_or_range", 3.2, reject_future)
            once("invalid", 3.5, reject_invalid)
            once("malformed", 3.7, lambda: transmit(b"invalid codec demo", "malformed datagram"))
            once("barrier", 6., lambda: op("STOP"))
            once("manual_replay", 7.05, lambda: peer.socket.sendto(encode_op(OperatorRequest(peer.seq-100, "MODE", ("TRACKER",))), peer.endpoint))
            once("resume", 7.2, lambda: op("MODE", "TRACKER"))
            once("stop", 9., lambda: op("STOP"))
            if t >= 10.:
                break
        else:
            raise TimeoutError("no completed live demonstration within --timeout")
    except (ValueError, OSError, TimeoutError, KeyError, TypeError) as failure:
        error = f"{type(failure).__name__}: {failure}"
    finally:
        # Independent all-stop also works with a MOVE-only custom codec.
        try:
            peer.send("STOP")
        finally:
            if inputs:
                inputs.close()
            sender.close()
            peer.close()

    def rows(lo, hi):
        return [r for r in statuses if lo <= r["t"] < hi]

    def zero(row):
        return all(abs(row["gimbal"][key]) < 1e-8 for key in ("pan_rate_cmd_rad_s", "tilt_rate_cmd_rad_s"))

    checks = {
        "manual_ignores_motion": bool(rows(.4, .8)) and all(r["status"]["mode"] == "MANUAL" and zero(r) for r in rows(.4, .8)),
        "tracker_motion": any(r["status"]["mode"] == "TRACKER" and abs(r["gimbal"]["pan_rate_cmd_rad_s"]) > .02 for r in rows(2., 2.9)),
        "timeout_decay_observed": any(r["gimbal"]["safety_state"] == 2 for r in rows(3., 4.5)),
        "silence_reaches_zero": bool(rows(4.2, 4.5)) and all(zero(r) for r in rows(4.2, 4.5)),
        "stop_barrier_ignores_fresh_input": bool(rows(6.5, 7.)) and all(r["status"]["mode"] == "MANUAL" and zero(r) for r in rows(6.5, 7.)),
        "explicit_resume": any(r["status"]["mode"] == "TRACKER" and not zero(r) for r in rows(8., 8.6)),
        "final_manual_zero_rates_wheels": bool(rows(9.5, 10.1)) and all(r["status"]["mode"] == "MANUAL" and zero(r) and r["status"]["wheel_rates_rad_s"] == [0., 0.] for r in rows(9.5, 10.1)),
        "completed_without_error": error is None,
    }
    if args.mode == "measurements":
        checks["clear_returns_manual"] = any(r["status"]["mode"] == "MANUAL" and zero(r) for r in rows(5.7, 6.))
        checks["camera_transition"] = any(r["status"].get("camera_id") == 2 and r["status"].get("tracking_valid") for r in rows(4.8, 5.3))
        reasons = ("replayed measurement", "stale/future measurement", "bearing outside supported forward hemisphere", "manual: stale sequence")
    else:
        reasons = ("stale_seq", "rate_out_of_range", "non_finite_rate", "manual: stale sequence")
    messages = [r["status"].get("message", "") for r in statuses]
    checks["semantic_refusals_observed"] = all(any(reason in message for message in messages) for reason in reasons)
    checks["malformed_refusal_observed"] = any(r["status"].get("health", {}).get("malformed_inputs", 0) > 0 for r in statuses)
    report = dict(mode=args.mode, synthetic_measurements=True, checks=checks, error=error, events=events, statuses=statuses, scored_acceptance_run=False)
    (output / "control.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(dict(checks=checks, error=error), indent=2))
    return 0 if all(checks.values()) else 1

if __name__ == "__main__":
    raise SystemExit(main())
