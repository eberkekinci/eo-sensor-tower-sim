"""External Session 11 tracker: selected-camera appearance tracking and safe control."""
from __future__ import annotations

import argparse
import math
import time
from pathlib import Path

import cv2

from .command_sender import CommandSender
from .config import load_config
from .diagnostics import CalibrationLog, TrackerEventLog
from .imu_receiver import PayloadImuReceiver
from .metadata_receiver import MetadataReceiver
from .opencv_tracker import OpenCvTracker, TrackingBox, TrackerBoxError, TrackerUnavailableError
from .ui import TrackerUi
from .video_receiver import VideoReceiverWorker
from .visual_servo import VisualCommand, rate_command_from_errors, visual_command

from eo_runtime.host import enable_high_resolution_timer
from eo_runtime.paths import project_root
ROOT = project_root()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=ROOT / "example_apps/tracker/config/tracker.yaml")
    parser.add_argument("--tracker", choices=("csrt", "kcf"))
    arguments = parser.parse_args()
    config = load_config(arguments.config, ROOT)
    enable_high_resolution_timer()  # 1 ms Windows timer for receive/command loops; no-op elsewhere
    cv2.setNumThreads(config.opencv_threads)

    workers = [VideoReceiverWorker(camera, config) for camera in config.cameras]
    workers_by_camera = {worker.camera.camera_id: worker for worker in workers}
    algorithm = arguments.tracker or config.tracker_type
    ui = TrackerUi(config)
    ui.set_algorithm(algorithm)
    commands = CommandSender(config)
    metadata = MetadataReceiver({
        index + 1: (config.command_host, port)
        for index, port in enumerate(config.metadata_ports)
    })
    imu = PayloadImuReceiver(config)
    calibration = CalibrationLog(config.calibration_log, config.log_queue_capacity)
    events = TrackerEventLog(config.event_log, config.interface_version, config.log_queue_capacity)

    active: OpenCvTracker | None = None
    pending_control: tuple[int, int, TrackingBox] | None = None
    visual_base: VisualCommand | None = None
    visual_base_sim_ns: int | None = None
    current_sim_ns: int | None = None
    last_selected_frame_wall_ns = time.monotonic_ns()
    last_control_frame_wall_ns = last_selected_frame_wall_ns
    last_gyro_seq: int | None = None
    last_gyro_failure: str | None = None
    last_fov: dict[int, float] = {}
    state = "MANUAL"
    gyro_enabled = config.gyro_initial_enabled

    def receiver_fields() -> dict[str, object]:
        values: dict[str, object] = {}
        for camera_id, worker in workers_by_camera.items():
            diagnostics = worker.diagnostics()
            values[f"receiver_replacements_cam{camera_id}"] = diagnostics["latest_frame_replacements"]
            values[f"receiver_failures_cam{camera_id}"] = diagnostics["failures"]
        return values

    def record_event(event: str, reason: str = "", **values: object) -> None:
        imu_diagnostics = imu.diagnostics()
        row: dict[str, object] = {
            "wall_monotonic_ns": time.monotonic_ns(),
            "sim_time_ns": current_sim_ns if current_sim_ns is not None else "",
            "event": event, "state": state, "reason": reason,
            "camera_id": ui.selected, "tracker": algorithm,
            "gyro_mode": "VISUAL+GYRO" if gyro_enabled else "VISUAL",
            "metadata_misses": metadata.misses,
            "imu_seq": imu_diagnostics["latest_seq"] or "",
            "imu_seq_gaps": imu_diagnostics["sequence_gaps"],
            "imu_malformed": imu_diagnostics["malformed"],
            **receiver_fields(), **values,
        }
        events.record(row)

    def set_state(new_state: str, reason: str) -> None:
        nonlocal state
        if new_state != state:
            state = new_state
            ui.set_status(state)
            record_event("state_transition", reason)

    def clear_tracking(reason: str, new_state: str = "MANUAL") -> None:
        nonlocal active, pending_control, visual_base, visual_base_sim_ns
        nonlocal last_gyro_seq, last_gyro_failure
        active = None
        pending_control = None
        visual_base = None
        visual_base_sim_ns = None
        last_gyro_seq = None
        last_gyro_failure = None
        ui.set_tracker_box(None)
        commands.stop(reason)
        set_state(new_state, reason)

    def drain_command_evidence() -> None:
        for record in commands.take_records():
            record_event(
                "command", record.reason,
                wall_monotonic_ns=record.wall_monotonic_ns,
                command_seq=record.seq, command_kind=record.kind.name,
                pan_rate_cmd_rad_s=record.pan_rate_rad_s,
                tilt_rate_cmd_rad_s=record.tilt_rate_rad_s,
            )

    try:
        for worker in workers:
            worker.start()
        commands.start()
        metadata.start()
        imu.start()
        ui.set_gyro_enabled(gyro_enabled)
        ui.show()
        record_event("startup", config.interface_version)
        running = True
        while running:
            received_selected_frame = False
            for worker in workers:
                frame = worker.slot.take()
                if frame is None:
                    continue
                is_selected = frame.camera_id == ui.selected
                received_selected_frame = received_selected_frame or is_selected
                ui.update(frame)
                if not is_selected:
                    continue
                last_selected_frame_wall_ns = time.monotonic_ns()
                if active is None:
                    continue
                image = ui.selected_image()
                if image is None:
                    continue
                box = active.update(image)
                if box is None:
                    clear_tracking("tracking_lost", "LOST")
                    record_event("tracking_lost", "opencv_update_failed", rtp_timestamp=frame.rtp_timestamp)
                else:
                    ui.set_tracker_box(box)
                    pending_control = (frame.camera_id, frame.rtp_timestamp, box)

            if pending_control is not None:
                camera_id, rtp_timestamp, box = pending_control
                meta = metadata.get(camera_id, rtp_timestamp)
                if meta is not None:
                    current_sim_ns = meta.sim_time_ns
                    last_control_frame_wall_ns = time.monotonic_ns()
                    old_fov = last_fov.get(camera_id)
                    if old_fov is not None and not math.isclose(old_fov, meta.horizontal_fov_rad):
                        record_event(
                            "fov_changed", "metadata", frame_seq=meta.sequence,
                            rtp_timestamp=rtp_timestamp,
                            horizontal_fov_rad=meta.horizontal_fov_rad,
                        )
                    last_fov[camera_id] = meta.horizontal_fov_rad
                    u, v = box.center
                    visual = visual_command(
                        u, v, config.width_px, config.height_px, meta.horizontal_fov_rad,
                        config.kp_pan, config.kp_tilt, config.deadband_px,
                        config.max_auto_pan_rate_rad_s, config.max_auto_tilt_rate_rad_s,
                    )
                    commands.motion(visual.pan_rate_rad_s, visual.tilt_rate_rad_s, "visual_tracking")
                    visual_base = visual
                    visual_base_sim_ns = meta.sim_time_ns
                    last_gyro_seq = None
                    last_gyro_failure = None
                    calibration.record({
                        "sim_time_ns": meta.sim_time_ns, "frame_seq": meta.sequence,
                        "camera_id": camera_id, "rtp_timestamp": rtp_timestamp,
                        "error_x_px": visual.error_x_px, "error_y_px": visual.error_y_px,
                        "pan_error_rad": visual.pan_error_rad,
                        "tilt_error_rad": visual.tilt_error_rad,
                        "pan_rate_rad_s": visual.pan_rate_rad_s,
                        "tilt_rate_rad_s": visual.tilt_rate_rad_s, "tracker": algorithm,
                    })
                    record_event(
                        "visual_measurement", "matched_metadata",
                        frame_seq=meta.sequence, rtp_timestamp=rtp_timestamp,
                        horizontal_fov_rad=meta.horizontal_fov_rad,
                        box_x_px=box.x, box_y_px=box.y,
                        box_width_px=box.width, box_height_px=box.height,
                        error_x_px=visual.error_x_px, error_y_px=visual.error_y_px,
                        pan_error_visual_rad=visual.pan_error_rad,
                        tilt_error_visual_rad=visual.tilt_error_rad,
                        pan_error_control_rad=visual.pan_error_rad,
                        tilt_error_control_rad=visual.tilt_error_rad,
                        pan_rate_cmd_rad_s=visual.pan_rate_rad_s,
                        tilt_rate_cmd_rad_s=visual.tilt_rate_rad_s,
                    )
                    pending_control = None

            if gyro_enabled and active is not None and visual_base is not None and visual_base_sim_ns is not None:
                propagation = imu.propagation_since(visual_base_sim_ns)
                if propagation.valid and propagation.imu_seq != last_gyro_seq:
                    pan_error = visual_base.pan_error_rad + propagation.delta_pan_rad
                    tilt_error = visual_base.tilt_error_rad + propagation.delta_tilt_rad
                    pan_rate, tilt_rate = rate_command_from_errors(
                        pan_error, tilt_error, config.kp_pan, config.kp_tilt,
                        config.max_auto_pan_rate_rad_s, config.max_auto_tilt_rate_rad_s,
                    )
                    commands.motion(pan_rate, tilt_rate, "gyro_propagation")
                    last_gyro_seq = propagation.imu_seq
                    last_gyro_failure = None
                    record_event(
                        "gyro_propagation", "ok", sim_time_ns=propagation.sim_time_ns,
                        pan_error_visual_rad=visual_base.pan_error_rad,
                        tilt_error_visual_rad=visual_base.tilt_error_rad,
                        gyro_delta_pan_rad=propagation.delta_pan_rad,
                        gyro_delta_tilt_rad=propagation.delta_tilt_rad,
                        pan_error_control_rad=pan_error,
                        tilt_error_control_rad=tilt_error,
                        pan_rate_cmd_rad_s=pan_rate, tilt_rate_cmd_rad_s=tilt_rate,
                        imu_seq=propagation.imu_seq,
                    )
                elif not propagation.valid and propagation.reason not in ("no_new_sample", last_gyro_failure):
                    last_gyro_failure = propagation.reason
                    record_event("gyro_fallback", propagation.reason)

            now_ns = time.monotonic_ns()
            stale_ns = round(config.selected_video_stale_timeout_s * 1_000_000_000)
            if active is not None and now_ns - last_selected_frame_wall_ns > stale_ns:
                clear_tracking("selected_video_stale", "LOST")
                record_event("stream_failure", "selected_video_stale")
            elif active is not None and now_ns - last_control_frame_wall_ns > stale_ns:
                clear_tracking("camera_metadata_stale", "LOST")
                record_event("stream_failure", "camera_metadata_stale")
            elif active is not None:
                fatal = workers_by_camera[ui.selected].diagnostics()["fatal_error"]
                if fatal:
                    clear_tracking("selected_receiver_failed", "LOST")
                    record_event("stream_failure", str(fatal))

            if received_selected_frame or ui.needs_redraw:
                ui.show()
            key = cv2_wait_key()
            if not ui.is_open():
                key = ord("q")
            running, action = ui.handle_key(key)

            if action in ("source_changed", "box_changed", "algorithm_changed", "quit"):
                clear_tracking(action, "EXITING" if action == "quit" else "MANUAL")
                record_event("operator_action", action)
            if action == "algorithm_changed":
                algorithm = "kcf" if algorithm == "csrt" else "csrt"
                ui.set_algorithm(algorithm)
                record_event("algorithm_changed", algorithm)
            if action == "gyro_changed":
                gyro_enabled = not gyro_enabled
                ui.set_gyro_enabled(gyro_enabled)
                commands.stop("gyro_mode_changed")
                last_gyro_seq = None
                last_gyro_failure = None
                record_event("gyro_mode_changed", "enabled" if gyro_enabled else "disabled")

            if key in (ord("a"), ord("d"), ord("w"), ord("s"), ord("x"), ord("c")):
                if active is not None:
                    clear_tracking("manual_authority", "MANUAL")
                else:
                    pending_control = None
                    visual_base = None
                    ui.set_tracker_box(None)
                    set_state("MANUAL", "manual_authority")
            if key == ord("a"):
                commands.manual(+config.manual_pan_rate_rad_s, 0.0, "manual_pan_left")
            if key == ord("d"):
                commands.manual(-config.manual_pan_rate_rad_s, 0.0, "manual_pan_right")
            if key == ord("w"):
                commands.manual(0.0, -config.manual_tilt_rate_rad_s, "manual_tilt_up")
            if key == ord("s"):
                commands.manual(0.0, +config.manual_tilt_rate_rad_s, "manual_tilt_down")
            if key == ord("x"):
                commands.stop("operator_stop")
                record_event("operator_action", "stop")
            if key == ord("c"):
                commands.center()
                record_event("operator_action", "center")
            if key == ord(" "):
                image = ui.selected_image()
                if image is not None:
                    clear_tracking("reacquire", "MANUAL")
                    x, y, width, height = ui.acquisition()
                    try:
                        candidate = OpenCvTracker(
                            algorithm, config.box_min_size_px, config.box_max_fraction)
                        box = TrackingBox(float(x), float(y), float(width), float(height))
                        candidate.initialize(image, box)
                        active = candidate
                        last_selected_frame_wall_ns = time.monotonic_ns()
                        last_control_frame_wall_ns = last_selected_frame_wall_ns
                        ui.set_tracker_box(box)
                        set_state("TRACKING", "operator_acquire")
                        record_event(
                            "acquired", "operator_acquire",
                            box_x_px=x, box_y_px=y,
                            box_width_px=width, box_height_px=height,
                        )
                    except (TrackerBoxError, TrackerUnavailableError) as error:
                        print(f"[tracker] acquisition failed: {error}")
                        clear_tracking("acquisition_failed", "LOST")
                        record_event("acquisition_failed", str(error))
            drain_command_evidence()
    finally:
        commands.close()
        drain_command_evidence()
        metadata.close()
        imu.close()
        calibration.close()
        for worker in workers:
            worker.close()
        record_event(
            "shutdown",
            f"application_exit;event_log_dropped={events.dropped};"
            f"calibration_log_dropped={calibration.dropped};"
            f"command_history_dropped={commands.records_dropped}",
        )
        events.close()
        ui.close()
    return 0


def cv2_wait_key() -> int:
    return cv2.waitKey(20) & 0xFF


if __name__ == "__main__":
    raise SystemExit(main())
