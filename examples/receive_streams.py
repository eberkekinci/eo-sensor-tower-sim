#!/usr/bin/env python3
"""Reconstruct all video, match sidecars and decode every non-video output."""
from __future__ import annotations
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import time
import yaml

from client_common import ROOT, DECODERS, FrameJoin, UdpInputs, wire
from eo_network.rtp_clock import RtpClock
from eo_network.config import telemetry_entries
from eo_network.protocols.example_timestamped import decode_lrf
from tracker.config import load_config
from tracker.video_receiver import VideoReceiverWorker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--expected-sim-duration", type=int, default=8)
    parser.add_argument("--timeout", type=float, default=40)
    parser.add_argument("--lrf-codec", choices=("eot1", "elrf"), default="eot1")
    args = parser.parse_args()
    if args.expected_sim_duration <= 0 or args.timeout <= 0:
        parser.error("durations must be positive")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    cfg = load_config(ROOT / "example_apps/tracker/config/tracker.yaml", ROOT)
    if cfg.camera_fps_numerator / cfg.camera_fps_denominator != 25:
        parser.error("this baseline example expects 25 fps")
    network = yaml.safe_load((ROOT / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    host = network["outbound"]["host"]
    # scene_truth is the oracle tracker's debug stream: leave its port to it.
    endpoints = {name: (host, value["port"]) for name, value in telemetry_entries(network).items()
                 if name != "scene_truth"}
    # Only the cameras the tower carries stream (config/towers.yaml).
    camera_ids = [camera.camera_id for camera in cfg.cameras]
    endpoints.update({camera.name + "_metadata": (host, cfg.metadata_ports[camera.camera_id]) for camera in cfg.cameras})
    counts, matched, errors = Counter(), Counter(), Counter()
    previous = {}
    workers = []
    inputs = None
    join = FrameJoin(cfg.cameras, cfg.payload_type)
    clock = RtpClock(network["rtp"]["clock_rate_hz"], network["rtp"]["epoch_offset_ticks"])
    geometry_period_ns = round(float(telemetry_entries(network)["sensor_geometry"]["period_s"]) * 1e9)
    # Publication period per stream; geometry repeats a static frame tree.
    periods = {name: geometry_period_ns if name == "sensor_geometry" else
               40_000_000 if name.endswith("_metadata") or name == "lrf_range" else 8_000_000
               for name in endpoints}
    expected = {name: args.expected_sim_duration * 1_000_000_000 // period for name, period in periods.items()}
    csv_file = (output / "samples.csv").open("x", newline="", encoding="utf-8")
    rows = csv.DictWriter(csv_file, fieldnames=("stream", "seq", "sim_time_ns", "rtp_timestamp", "values"))
    rows.writeheader()
    try:
        inputs = UdpInputs(endpoints)
        for camera in cfg.cameras:
            worker = VideoReceiverWorker(camera, cfg)
            workers.append(worker)
            worker.start()
        print(f"READY: {len(workers)} video and {len(endpoints)} telemetry endpoints; start an eight-second rig", flush=True)
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            for name, data in inputs.read():
                try:
                    if name == "lrf_range" and args.lrf_codec == "elrf":
                        p = decode_lrf(data)
                        h = wire.Header(wire.MessageType.LRF_RANGE, p.seq, p.sim_time_ns, clock.ticks_for_ns(p.sim_time_ns), 0)
                        values = {"range_m": p.range_m, "in_configured_range": p.in_configured_range}
                    else:
                        h, payload = wire.decode(data)
                        kind, decoder = (wire.MessageType.CAMERA_METADATA, wire.decode_camera_metadata) if name.endswith("_metadata") else DECODERS[name]
                        if h.message_type != kind:
                            raise ValueError("wrong stream type")
                        values = decoder(payload)
                    period = periods[name]
                    if h.rtp_timestamp != clock.ticks_for_ns(h.sim_time_ns):
                        raise ValueError("RTP/capture clock disagreement")
                    if name in previous:
                        seq, stamp = previous[name]
                        if h.seq != seq + 1 or h.sim_time_ns != stamp + period:
                            errors[name + ":sequence_or_cadence"] += 1
                    elif (h.seq != (1 if name in ("gimbal_state", "sensor_geometry") else 0)
                          or h.sim_time_ns != (8_000_000 if name == "sensor_geometry" else period)):
                        errors[name + ":missed_start"] += 1
                    previous[name] = (h.seq, h.sim_time_ns)
                    counts[name] += 1
                    rows.writerow(dict(stream=name, seq=h.seq, sim_time_ns=h.sim_time_ns, rtp_timestamp=h.rtp_timestamp, values=json.dumps(values)))
                    if name.endswith("_metadata"):
                        if f"cam{values['camera_id']}" != name.removesuffix("_metadata"):
                            raise ValueError("metadata on wrong endpoint")
                        join.add_metadata(h, values)
                except (ValueError, KeyError) as error:
                    errors[str(error)] += 1
            for worker in workers:
                frame = worker.slot.take()
                if frame is not None:
                    join.add_frame(frame)
            for frame, header, values in join.take():
                camera = frame.camera_id
                matched[camera] += 1
                if frame.monochrome and not (frame.yuyv[:, :, 1] == 128).all():
                    errors["nonneutral_mono_chroma"] += 1
                if matched[camera] == 1:
                    frame.yuyv.tofile(output / f"camera{camera}.yuyv")
                    (output / f"camera{camera}.json").write_text(json.dumps({"seq": header.seq, "sim_time_ns": header.sim_time_ns, "rtp_timestamp": header.rtp_timestamp, **values}, indent=2) + "\n", encoding="utf-8")
            if all(counts[n] >= v for n, v in expected.items()) and all(matched[i] >= args.expected_sim_duration * 25 for i in camera_ids):
                break
    finally:
        csv_file.close()
        if inputs:
            inputs.close()
        for worker in workers:
            worker.close()
    native = {w.camera.name: w.diagnostics() for w in workers}
    bad_native = ("failures", "malformed_packets", "unexpected_payload_type_packets", "unexpected_ssrc_packets", "duplicate_packets", "reordered_packets", "lost_packets", "stale_packets", "frames_incomplete", "frames_dropped", "frames_expired", "frames_evicted", "latest_frame_replacements")
    checks = {
        "all_stream_counts": all(counts[n] == v for n, v in expected.items()),
        "matched_all_frames": all(matched[i] == args.expected_sim_duration * 25 for i in camera_ids),
        "no_decode_cadence_identity_errors": not errors,
        "bounded_join_without_eviction": join.evicted == 0 and not join.frames and not join.metadata,
        "clean_complete_native_video": len(native) == len(camera_ids) and all(s["frames_complete"] == args.expected_sim_duration * 25 and not s["fatal_error"] and all(s[n] == 0 for n in bad_native) for s in native.values()),
    }
    report = dict(checks=checks, counts=counts, matched_frames=matched, errors=errors, native=native, lrf_codec=args.lrf_codec, scored_acceptance_run=False)
    (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
