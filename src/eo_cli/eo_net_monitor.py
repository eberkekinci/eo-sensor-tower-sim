#!/usr/bin/env python3
'External test receiver for every non-video EO sensor tower stream.'
from __future__ import annotations

import argparse
import csv
import json
import selectors
import socket
import struct
import sys
import time
from collections import defaultdict
from pathlib import Path

from eo_runtime import host as os_host
from eo_runtime.paths import project_root
PROJECT_ROOT = project_root()

import yaml  # noqa: E402

from eo_network import wire  # noqa: E402
from eo_acquisition.config_loader import load_layout  # noqa: E402
from eo_network.config import COPIED_VEHICLE_STREAMS, TOWER_TELEMETRY_STREAMS, telemetry_entries  # noqa: E402
from eo_network.rtp_clock import RTP_TIMESTAMP_MODULUS, RtpClock  # noqa: E402

NS_PER_S = 1_000_000_000

DECODERS = {
    wire.MessageType.PAYLOAD_IMU: wire.decode_imu,
    wire.MessageType.VEHICLE_IMU: wire.decode_imu,
    wire.MessageType.LRF_RANGE: wire.decode_lrf,
    wire.MessageType.PAN_TILT_STATE: wire.decode_pan_tilt,
    wire.MessageType.GIMBAL_STATE: wire.decode_gimbal_state,
    wire.MessageType.CAMERA_METADATA: wire.decode_camera_metadata,
    wire.MessageType.SENSOR_GEOMETRY: wire.decode_sensor_geometry,
}


def nominal_period_ns(name: str, geometry_period_s: float = 1.0) -> int:
    """Each stream's publication period in simulation time (a copied tower's
    `tower_b/lrf_range` has the period of `lrf_range`)."""
    name = name.rsplit("/", 1)[-1]
    if name == "sensor_geometry":
        return round(geometry_period_s * NS_PER_S)
    return 40_000_000 if name.endswith("_metadata") or name == "lrf_range" else 8_000_000


class StreamStats:
    """Per-stream counters. Rates come from simulation time, never arrival time."""

    def __init__(self, name: str, nominal_ns: int | None = None) -> None:
        self.name = name
        self.nominal_ns = nominal_period_ns(name) if nominal_ns is None else nominal_ns
        self.datagrams = 0
        self.bytes = 0
        self.malformed = 0
        self.reasons: dict[str, int] = defaultdict(int)
        self.first_sim_ns: int | None = None
        self.last_sim_ns: int | None = None
        self.first_seq: int | None = None
        self.last_seq: int | None = None
        self.seq_gaps = 0
        self.missing_samples = 0
        self.first_arrival: float | None = None
        self.last_arrival: float | None = None
        self.last_payload: dict | None = None
        self.last_kernel_ns: int | None = None
        self.last_kernel_interval_ns: int | None = None
        self.min_kernel_interval_ns: int | None = None
        self.kernel_stacked_pairs = 0

    def record_kernel_arrival(self, timestamp_ns: int) -> None:
        """Score spacing using Linux UDP receive timestamps, not Python wakeups."""
        if self.last_kernel_ns is not None:
            interval = timestamp_ns - self.last_kernel_ns
            nominal = self.nominal_ns
            if (self.last_kernel_interval_ns is not None and
                    self.last_kernel_interval_ns > 1.25 * nominal and
                    interval < 0.75 * nominal):
                self.kernel_stacked_pairs += 1
            self.min_kernel_interval_ns = (
                interval if self.min_kernel_interval_ns is None else
                min(self.min_kernel_interval_ns, interval))
            self.last_kernel_interval_ns = interval
        self.last_kernel_ns = timestamp_ns

    def record(
        self, header: wire.Header, payload_bytes: int, decoded: dict,
        arrival_ns: int | None = None,
    ) -> int:
        arrival_ns = os_host.monotonic_ns() if arrival_ns is None else arrival_ns
        now = arrival_ns / NS_PER_S
        self.datagrams += 1
        self.bytes += payload_bytes
        self.last_payload = decoded
        if self.first_sim_ns is None:
            self.first_sim_ns = header.sim_time_ns
            self.first_seq = header.seq
            self.first_arrival = now
        elif self.last_seq is not None and header.seq > self.last_seq + 1:
            # A gap means the bounded queue dropped data upstream
            # (interface_contract.md §2). It is loss, never elapsed time.
            self.seq_gaps += 1
            self.missing_samples += header.seq - self.last_seq - 1
        self.last_sim_ns = header.sim_time_ns
        self.last_seq = header.seq
        self.last_arrival = now
        return arrival_ns

    @property
    def sim_span_s(self) -> float:
        if self.first_sim_ns is None or self.last_sim_ns is None:
            return 0.0
        return (self.last_sim_ns - self.first_sim_ns) / NS_PER_S

    @property
    def sim_rate_hz(self) -> float:
        """Rate in SIMULATION time. This is the number that must match baseline."""
        span = self.sim_span_s
        return (self.datagrams - 1) / span if span > 0 else 0.0

    @property
    def wall_rate_hz(self) -> float:
        if self.first_arrival is None or self.last_arrival is None:
            return 0.0
        span = self.last_arrival - self.first_arrival
        return (self.datagrams - 1) / span if span > 0 else 0.0


def geometry_period_s() -> float:
    document = yaml.safe_load((PROJECT_ROOT / "config" / "network.yaml").read_text(encoding="utf-8"))
    entry = telemetry_entries(document["network"]).get("sensor_geometry", {})
    return float(entry.get("period_s", 1.0))


def load_endpoints() -> tuple[dict[str, tuple[str, int]], RtpClock]:
    document = yaml.safe_load((PROJECT_ROOT / "config" / "network.yaml").read_text(encoding="utf-8"))
    network = document["network"]
    host = network["outbound"]["host"]
    endpoints: dict[str, tuple[str, int]] = {}
    for stream, entry in telemetry_entries(network).items():
        # scene_truth is the oracle tracker's debug stream: leave its port to it.
        if entry.get("enabled", True) and stream != "scene_truth":
            endpoints[stream] = (host, entry["port"])
    # Every further tower's own streams and its copies of the vehicle streams, on
    # its port block, as <tower>/<stream>.
    layout = load_layout(PROJECT_ROOT)
    step = int(network.get("port_block_step", 1000))
    for tower in layout.towers[1:]:
        for stream, entry in telemetry_entries(network).items():
            if entry.get("enabled", True) and stream in (*TOWER_TELEMETRY_STREAMS, *COPIED_VEHICLE_STREAMS):
                endpoints[f"{tower.name}/{stream}"] = (host, entry["port"] + tower.port_block * step)
    # Only the cameras a tower carries stream (config/towers.yaml).
    carried = set(layout.placed_cameras())
    for stream, entry in network["outbound"]["video_metadata"].items():
        if entry.get("enabled", True) and stream in carried:
            endpoints[f"{stream}_metadata"] = (host, entry["port"])
    rtp = network["rtp"]
    return endpoints, RtpClock(rtp["clock_rate_hz"], rtp.get("epoch_offset_ticks", 0))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--duration", type=float, default=30.0,
                        help="seconds to listen (default 30)")
    parser.add_argument("--csv", type=Path, help="write the per-stream summary here")
    parser.add_argument("--samples-csv", type=Path,
                        help="write every received sample's header here")
    parser.add_argument("--quiet", action="store_true", help="suppress periodic output")
    parser.add_argument("--kernel-timestamps", action="store_true",
                        help="capture Linux SO_TIMESTAMPNS UDP arrival times (Linux only)")
    parser.add_argument("--arrival-score-json", type=Path,
                        help="score kernel arrival spacing for every delivered EOT1 stream")
    parser.add_argument("--expected-sim-duration", type=float,
                        help="require exact full-run sample counts in arrival score")
    parser.add_argument("--interval", type=float, default=5.0,
                        help="seconds between progress lines (default 5)")
    arguments = parser.parse_args()
    if arguments.kernel_timestamps and not sys.platform.startswith("linux"):
        parser.error("--kernel-timestamps needs Linux SO_TIMESTAMPNS. On this system the monitor "
                     "records user-space arrival times, which are non-certifying for the "
                     "wire-arrival acceptance gate; certify timing on Ubuntu.")
    if arguments.arrival_score_json is not None and not arguments.kernel_timestamps:
        parser.error("--arrival-score-json requires --kernel-timestamps")
    os_host.enable_high_resolution_timer()

    endpoints, clock = load_endpoints()
    geometry_period = geometry_period_s()
    selector = selectors.DefaultSelector()
    stats: dict[str, StreamStats] = {}
    sockets = []
    for stream, (host, port) in sorted(endpoints.items()):
        handle = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        handle.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        if arguments.kernel_timestamps:
            # Linux SO_TIMESTAMPNS (value 35); Python 3.12 need not expose it.
            handle.setsockopt(socket.SOL_SOCKET, 35, 1)
        handle.bind((host, port))
        handle.setblocking(False)
        selector.register(handle, selectors.EVENT_READ, stream)
        sockets.append(handle)
        stats[stream] = StreamStats(stream, nominal_period_ns(stream, geometry_period))
    print(f"listening on {len(endpoints)} streams for {arguments.duration:.0f} s; arrival times: "
          + ("kernel SO_TIMESTAMPNS" if arguments.kernel_timestamps else "user-space host clock (non-certifying)"))
    for stream, (host, port) in sorted(endpoints.items()):
        print(f"  {stream:24s} {host}:{port}")

    sample_rows: list[dict] = []
    deadline = time.monotonic() + arguments.duration
    next_report = time.monotonic() + arguments.interval
    while time.monotonic() < deadline:
        for key, _mask in selector.select(timeout=0.2):
            stream = key.data
            entry = stats[stream]
            while True:
                try:
                    kernel_ns = None
                    if arguments.kernel_timestamps:
                        datagram, ancillary, _flags, _address = key.fileobj.recvmsg(65535, 128)
                        for level, kind, value in ancillary:
                            if level == socket.SOL_SOCKET and kind == 35 and len(value) >= 16:
                                seconds, nanoseconds = struct.unpack("qq", value[:16])
                                kernel_ns = seconds * NS_PER_S + nanoseconds
                        if kernel_ns is None:
                            raise RuntimeError(f"{stream}: missing SO_TIMESTAMPNS on received UDP packet")
                    else:
                        datagram = key.fileobj.recv(65535)
                except BlockingIOError:
                    break
                try:
                    header, payload = wire.decode(datagram)
                    decoder = DECODERS.get(header.message_type)
                    decoded = decoder(payload) if decoder else {}
                except wire.WireError as error:
                    entry.malformed += 1
                    entry.reasons[error.reason] += 1
                    continue
                arrival_ns = entry.record(header, len(datagram), decoded)
                if kernel_ns is not None:
                    entry.record_kernel_arrival(kernel_ns)
                if arguments.samples_csv is not None:
                    sample_rows.append({
                        "stream": stream, "type": header.message_type.name,
                        "seq": header.seq,
                        "sim_time_s": f"{header.sim_time_ns / NS_PER_S:.9f}",
                        "rtp_timestamp": header.rtp_timestamp,
                        "arrival_monotonic_ns": arrival_ns,
                        "kernel_arrival_realtime_ns": kernel_ns,
                        "bytes": len(datagram),
                    })
        if not arguments.quiet and time.monotonic() >= next_report:
            next_report += arguments.interval
            live = [f"{name.replace('_metadata', '/meta')}={entry.sim_rate_hz:.1f}Hz"
                    for name, entry in sorted(stats.items()) if entry.datagrams]
            print("  " + "  ".join(live))

    for handle in sockets:
        handle.close()

    print("\n=== per-stream results (rates from EMBEDDED simulation time) ===")
    header_row = (f"{'stream':24s} {'datagrams':>9s} {'sim Hz':>8s} {'wall Hz':>8s} "
                  f"{'sim span':>9s} {'gaps':>5s} {'lost':>5s} {'bad':>4s}")
    print(header_row)
    print("-" * len(header_row))
    summary_rows = []
    for name, entry in sorted(stats.items()):
        print(f"{name:24s} {entry.datagrams:9d} {entry.sim_rate_hz:8.2f} "
              f"{entry.wall_rate_hz:8.2f} {entry.sim_span_s:9.2f} {entry.seq_gaps:5d} "
              f"{entry.missing_samples:5d} {entry.malformed:4d}")
        if entry.reasons:
            print(f"{'':24s}   refusals: "
                  + ", ".join(f"{k}={v}" for k, v in sorted(entry.reasons.items())))
        summary_rows.append({
            "stream": name, "datagrams": entry.datagrams, "bytes": entry.bytes,
            "sim_rate_hz": f"{entry.sim_rate_hz:.4f}",
            "wall_rate_hz": f"{entry.wall_rate_hz:.4f}",
            "sim_span_s": f"{entry.sim_span_s:.4f}",
            "first_seq": entry.first_seq, "last_seq": entry.last_seq,
            "seq_gaps": entry.seq_gaps, "missing_samples": entry.missing_samples,
            "malformed": entry.malformed,
        })

    # Camera metadata is the stream that proves identity and FOV are right.
    print("\n=== last camera metadata seen ===")
    for name, entry in sorted(stats.items()):
        if name.endswith("_metadata") and entry.last_payload:
            payload = entry.last_payload
            import math
            print(f"  {name:24s} camera_id={payload['camera_id']} "
                  f"{payload['width_px']}x{payload['height_px']} "
                  f"active_fov={math.degrees(payload['active_fov_rad']):.2f} deg "
                  f"ssrc=0x{payload['ssrc']:08X} pt={payload['payload_type']} "
                  f"pixel_code={payload['pixel_code']}")

    if arguments.arrival_score_json is not None:
        arrival_limits = yaml.safe_load((PROJECT_ROOT / "config/simulation.yaml").read_text(encoding="utf-8"))[
            "simulation"]["realtime_pacing"]["arrival_spacing"]
        failures = []
        stream_scores = {}
        for name, entry in sorted(stats.items()):
            nominal_ms = entry.nominal_ns / 1_000_000
            minimum_ms = (None if entry.min_kernel_interval_ns is None else
                          entry.min_kernel_interval_ns / 1_000_000)
            stacked_fraction = entry.kernel_stacked_pairs / max(1, entry.datagrams - 2)
            expected = (None if arguments.expected_sim_duration is None else
                        round(arguments.expected_sim_duration * 1000 / nominal_ms))
            stream_scores[name] = {
                "received": entry.datagrams, "expected": expected,
                "min_kernel_arrival_interval_ms": minimum_ms,
                "stacked_pairs": entry.kernel_stacked_pairs,
                "stacked_pair_fraction": stacked_fraction,
                "sequence_gaps": entry.seq_gaps,
                "missing_samples": entry.missing_samples,
                "malformed": entry.malformed,
            }
            if expected is not None and entry.datagrams != expected:
                failures.append(f"{name}: received {entry.datagrams}, expected {expected}")
            # Slower streams may arrive no closer than half their period; the
            # 125 Hz streams use the configured pacing floor.
            minimum_allowed_ms = (nominal_ms / 2 if nominal_ms >= 40 else
                                  float(arrival_limits["min_arrival_interval_ms"]))
            if minimum_ms is None or minimum_ms < minimum_allowed_ms:
                failures.append(f"{name}: kernel arrival minimum below {minimum_allowed_ms:g} ms")
            if stacked_fraction > float(arrival_limits["max_stacked_pair_fraction"]):
                failures.append(f"{name}: stacked-pair fraction above configured limit")
            if entry.seq_gaps or entry.missing_samples or entry.malformed:
                failures.append(f"{name}: sequence gap, loss, or malformed packet")
        result = {"status": "PASS" if not failures else "FAIL",
                  "timestamp_source": "Linux SO_TIMESTAMPNS",
                  "streams": stream_scores, "failures": failures}
        arguments.arrival_score_json.parent.mkdir(parents=True, exist_ok=True)
        arguments.arrival_score_json.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(f"arrival score: {result['status']} -> {arguments.arrival_score_json}")
        for failure in failures:
            print(f"  FAIL: {failure}")

    if arguments.csv is not None:
        arguments.csv.parent.mkdir(parents=True, exist_ok=True)
        with arguments.csv.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(summary_rows[0]),
                                    lineterminator="\n")
            writer.writeheader()
            writer.writerows(summary_rows)
        print(f"\nsummary written to {arguments.csv}")
    if arguments.samples_csv is not None and sample_rows:
        arguments.samples_csv.parent.mkdir(parents=True, exist_ok=True)
        with arguments.samples_csv.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(sample_rows[0]),
                                    lineterminator="\n")
            writer.writeheader()
            writer.writerows(sample_rows)
        print(f"{len(sample_rows)} sample headers written to {arguments.samples_csv}")

    received = sum(1 for entry in stats.values() if entry.datagrams)
    print(f"\n{received}/{len(stats)} streams received data.")
    arrival_passed = arguments.arrival_score_json is None or result["status"] == "PASS"
    return 0 if received == len(stats) and arrival_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
