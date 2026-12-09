"""Operator station: the manual console and the measurement tracker in one process.

The terminal takes every command and shows simulator status; the window shows
the selected camera with its symbology. OP1 requests go to the operator port and
EOM2 measurements to the tracker port, exactly as the two separate apps send
them. The simulator keeps authority, validation, timeout/decay and safety.

One loop drains frames, sends measurements, heartbeats OP1, draws and reads
keys. The heartbeat deliberately stays on this loop: if the station stalls,
the simulator's command-loss protection must see it.
"""
from __future__ import annotations

import argparse
import contextlib
import errno
import json
import socket
import time
from pathlib import Path
from typing import Any

import cv2

from eo_acquisition.config_loader import load_acquisition_config
from eo_network.protocol import KIND_LRF, KIND_SENSOR_GEOMETRY
from eo_operator.config import load_operator_config
from eo_operator.protocol import load_operator_codec
from eo_runtime.host import enable_ansi_console, enable_high_resolution_timer, ignore_udp_connreset
from eo_runtime.paths import project_root
from eo_tracking.config import load_tracking_config
from eo_tracking.measurement import TRACKER_VERSION, encode
from eo_tracking.producer import MeasurementProducer
from manual_control.app import Console
from manual_control.status_display import TerminalDisplay
from manual_control.terminal_keys import Key, KeyReader
from tracker.config import TrackerConfig, load_config
from tracker.imu_receiver import PayloadImuReceiver
from tracker.metadata_receiver import MetadataReceiver
from tracker.opencv_tracker import OpenCvTracker, TrackerBoxError, TrackerUnavailableError, TrackingBox
from tracker.video_receiver import VideoReceiverWorker

from .events import StationEventLog
from .keys import window_key
from .telemetry_receiver import TelemetryReceiver, load_client_decoder, load_telemetry_endpoint
from .session import AcquisitionError, MeasurementSession
from .station import Station, station_compact, station_information
from .symbology import StationWindow, render, to_bgr

ROOT = project_root()
# Terminal-key wait per loop when no frame arrived; frames come every 40 ms.
KEY_WAIT_S = 0.004
# "Address already in use": POSIX errno, and WSAEADDRINUSE on Windows.
SHARED_PORT_IN_USE = frozenset({errno.EADDRINUSE, 10048})


def _parse(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path,
                        default=ROOT / "example_apps/tracker/config/tracker.yaml")
    parser.add_argument("--output", type=Path, required=True,
                        help="Directory for station_events.csv and measurement_summary.json")
    parser.add_argument("--tracker", choices=("csrt", "kcf"))
    parser.add_argument("--timing-profile", default=None,
                        help="Camera timing grid; must match the simulator launcher selection")
    parser.add_argument("--headless-seconds", type=float, default=0,
                        help="Unattended run: no window or key input; acquire the centred box, "
                             "run N wall seconds, then STOP and exit")
    parser.add_argument("--tower", default=None,
                        help="Tower of config/towers.yaml to operate (default: the first tower)")
    return parser.parse_args(argv)


def tracker_factory(config: TrackerConfig):
    def create(algorithm: str, image: Any, box: tuple[int, int, int, int]) -> OpenCvTracker:
        tracker = OpenCvTracker(algorithm, config.box_min_size_px, config.box_max_fraction)
        try:
            tracker.initialize(image, TrackingBox(*map(float, box)))
        except (TrackerBoxError, TrackerUnavailableError) as error:
            raise AcquisitionError(str(error)) from error
        return tracker
    return create


def main(argv: list[str] | None = None) -> int:
    args = _parse(argv)
    config = load_config(args.config, ROOT, args.timing_profile, args.tower)
    operator = load_operator_config(ROOT)
    # The tower's OP1 port: port block 0's from config/operator.json, shifted by its block.
    operator_port = operator.port + config.port_shift
    headless = args.headless_seconds > 0
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    enable_high_resolution_timer()  # 1 ms Windows timer for the loop; no-op elsewhere
    cv2.setNumThreads(config.opencv_threads)
    producer = MeasurementProducer(load_tracking_config(ROOT), config.width_px, config.height_px)
    summary: dict[str, Any] = {
        "version": TRACKER_VERSION, "application": "operator_station",
        "timing_profile": config.timing_profile,
        "camera_rate_hz": config.camera_fps_numerator / config.camera_fps_denominator,
        "headless_seconds": args.headless_seconds,
    }

    # Cleanups run in reverse: final STOP first, the terminal restored last.
    with contextlib.ExitStack() as stack:
        # KeyReader refuses a non-interactive stdin before any port is bound.
        reader = None if headless else stack.enter_context(KeyReader())
        enable_ansi_console()  # VT escapes on legacy Windows consoles; no-op elsewhere
        display = TerminalDisplay(
            f"{operator.bind_host}:{operator_port}", refresh_hz=operator.display_refresh_hz,
            non_tty_interval_s=operator.non_tty_status_interval_s,
            is_tty=False if headless else None, title="EO operator station",
            information=station_information, compact=station_compact,
            acquire_hint="press Enter to acquire")
        stack.callback(display.close)
        window = None
        if not headless:
            window = StationWindow(config.display_scale)
            stack.callback(window.close)
        events = StationEventLog(output / "station_events.csv", config.log_queue_capacity)
        stack.callback(events.close)
        workers = []
        for camera in config.cameras:
            workers.append(VideoReceiverWorker(camera, config))
            stack.callback(workers[-1].close)
        metadata = MetadataReceiver({camera_id: (config.command_host, port)
                                     for camera_id, port in config.metadata_ports.items()})
        stack.callback(metadata.close)
        imu = PayloadImuReceiver(config)
        stack.callback(imu.close)
        # LRF and geometry are decoded with the simulator's configured codec.
        protocol_spec, decode = load_client_decoder(ROOT)
        lrf_config = load_acquisition_config(ROOT, config.timing_profile, config.tower).lrf
        receivers: dict[str, TelemetryReceiver | None] = {}
        geometry_unavailable = None
        for channel, kind in (("lrf_range", KIND_LRF), ("sensor_geometry", KIND_SENSOR_GEOMETRY)):
            endpoint = load_telemetry_endpoint(ROOT, channel, config.port_shift)
            receivers[channel] = None
            if not endpoint.enabled:
                continue
            try:
                receivers[channel] = TelemetryReceiver(endpoint, decode, kind)
            except OSError as error:
                # sensor_geometry is a vehicle stream with one port for every tower: a
                # second station on this host cannot bind it and runs without the laser mark.
                if channel != "sensor_geometry" or error.errno not in SHARED_PORT_IN_USE:
                    raise
                geometry_unavailable = f"port {endpoint.port} in use by another client"
                print(f"Operator station: sensor_geometry {geometry_unavailable}; "
                      "running without the laser mark.", flush=True)
                continue
            stack.callback(receivers[channel].close)
        lrf, geometry = receivers["lrf_range"], receivers["sensor_geometry"]
        summary["sensor_geometry_unavailable"] = geometry_unavailable
        summary["telemetry_protocol"] = protocol_spec
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        stack.callback(sender.close)
        sender.setblocking(False)
        ignore_udp_connreset(sender)
        tracker_address = (config.command_host, config.command_port)

        def send(measurement: Any) -> bool:
            try:
                sender.sendto(encode(measurement), tracker_address)
            except BlockingIOError:
                return False
            return True

        console = Console(operator.bind_host, operator_port, codec=load_operator_codec(operator.codec))
        stack.callback(console.socket.close)
        session = MeasurementSession(
            producer, send, tracker_factory(config), width_px=config.width_px,
            height_px=config.height_px, stale_timeout_s=config.selected_video_stale_timeout_s)
        station = Station(console, session, config, algorithm=args.tracker or config.tracker_type,
                          gyro_enabled=producer.config.gyro_initial_enabled,
                          record=events.record, note=display.note, lrf=lrf,
                          lrf_max_range_m=lrf_config.max_range_m,
                          # Five sample periods without a reading marks the range stale.
                          lrf_stale_s=5 * lrf_config.sampling_period_ms / 1000,
                          geometry=geometry, geometry_unavailable=geometry_unavailable)

        def final_stop() -> None:
            # Invalidate the track and request all-stop, as both separate apps do on exit.
            try:
                session.clear("application_exit")
            finally:
                console.send("STOP")
                station.event("shutdown", reason="all-stop requested")
        stack.callback(final_stop)

        for worker in workers:
            worker.start()
        metadata.start()
        imu.start()
        for receiver in receivers.values():
            if receiver is not None:
                receiver.start()
        display.start()
        station.event("startup", reason="headless" if headless else "interactive")
        try:
            _run(station, session, display, window, reader, workers, metadata, imu,
                 console, operator, args.headless_seconds)
        except KeyboardInterrupt:
            station.event("operator_key", key="Ctrl+C")
    summary.update(session.counters)
    summary.update({
        "operator_stops": station.operator_stops,
        "link_connected_seen": station.link_connected_seen,
        "tracker_authority_seen": station.tracker_authority_seen,
        # The last status before exit; the closing STOP lands after it.
        "last_seen_authority": station.status.get("mode"),
        "event_log_dropped": events.dropped,
    })
    reading = lrf.latest() if lrf is not None else None
    summary["lrf"] = {"enabled": lrf is not None,
                      **(lrf.diagnostics() if lrf is not None else {}),
                      "last_range_m": None if reading is None else reading.record.values.range_m}
    published = geometry.latest() if geometry is not None else None
    summary["sensor_geometry"] = {
        "enabled": geometry is not None, **(geometry.diagnostics() if geometry is not None else {}),
        "version": None if published is None else f"{published.record.values.version:08x}",
        "frames": None if published is None else [
            {"name": frame.name, "parent": frame.parent, "translation_m": list(frame.translation_m),
             "rotation_xyzw": list(frame.rotation_xyzw),
             "joint_axis": None if frame.joint_axis is None else list(frame.joint_axis)}
            for frame in published.record.values.frames]}
    (output / "measurement_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print("All-stop requested. Command-loss protection also applies.")
    return 0


def _run(station: Station, session: MeasurementSession, display: TerminalDisplay,
         window: StationWindow | None, reader: KeyReader | None, workers: list[VideoReceiverWorker],
         metadata: MetadataReceiver, imu: PayloadImuReceiver, console: Console,
         operator: Any, headless_seconds: float) -> None:
    clock = time.monotonic
    started = next_ping = clock()
    heartbeat_s = 1.0 / operator.heartbeat_hz
    by_camera = {worker.camera.camera_id: worker for worker in workers}
    headless_acquired = False

    def refresh_display(force: bool = False) -> None:
        display.update(console.status,
                       connected=console.feedback_connected(operator.status_timeout_s),
                       zoom_camera=station.selected, force=force, extra_rows=station.rows())

    while True:
        new_frame = False
        for worker in workers:
            # Unselected streams are still drained by their receiver threads.
            frame = worker.slot.take()
            if frame is None or frame.camera_id != station.selected:
                continue
            station.image, new_frame = to_bgr(frame), True
            if headless_seconds and not headless_acquired:
                station.acquire()
                headless_acquired = True
            session.on_selected_frame(frame.camera_id, frame.rtp_timestamp, station.image)
        session.match(metadata, imu.snapshot, station.gyro_enabled)
        session.check_stale()
        if session.tracking and by_camera[station.selected].diagnostics()["fatal_error"]:
            session.clear("selected_receiver_failed", "LOST")

        console.receive_status()
        changed = station.poll(console.status, console.feedback_connected(operator.status_timeout_s))
        now = clock()
        if now >= next_ping:
            console.send("PING")
            # A fixed grid keeps the configured rate despite loop jitter; after
            # a stall it restarts from now instead of sending a burst.
            next_ping += heartbeat_s
            if next_ping <= now:
                next_ping = now + heartbeat_s
            refresh_display()

        if window is not None:
            if new_frame or changed or station.dirty:
                laser, laser_note = station.laser_mark()
                window.show(render(
                    station.image, width=station.config.width_px, height=station.config.height_px,
                    camera=station.selected, algorithm=station.algorithm,
                    box_size=station.box_sizes[station.selected], acquisition=station.acquisition(),
                    track_box=session.box, track_state=session.state,
                    gyro_enabled=station.gyro_enabled, status=station.status,
                    connected=station.connected, laser=laser, laser_note=laser_note,
                    laser_warning=station.laser_warning))
                station.dirty = False
            key = window_key(window.poll())
            if key is None and not window.is_open():
                station.event("window_closed")
                key = Key("q")
            if key is not None:
                keep_running = station.handle_key(key)
                refresh_display(force=True)
                if not keep_running:
                    return
        if reader is not None:
            key = reader.read(0.0 if new_frame else KEY_WAIT_S)
            if key is not None:
                keep_running = station.handle_key(key)
                refresh_display(force=True)
                if not keep_running:
                    return
        elif now - started >= headless_seconds:
            return
        else:
            time.sleep(KEY_WAIT_S)
