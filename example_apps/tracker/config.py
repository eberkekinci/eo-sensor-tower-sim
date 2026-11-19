"""Strict, configuration-owned startup parameters for the external tracker."""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Any

import yaml

from eo_runtime.host import default_bridge_library_path


class TrackerConfigError(ValueError):
    """A tracker configuration is missing, inconsistent, or unsafe."""


@dataclass(frozen=True)
class CameraConfig:
    camera_id: int
    name: str
    host: str
    port: int
    ssrc: int


@dataclass(frozen=True)
class TrackerConfig:
    interface_version: str
    timing_profile: str
    library_path: Path
    width_px: int
    height_px: int
    camera_fps_numerator: int
    camera_fps_denominator: int
    payload_type: int
    receive_buffer_bytes: int
    receive_timeout_ms: int
    selected_camera: int
    acquisition_box_min_px: int
    acquisition_box_max_px: int
    acquisition_box_initial_px: int
    acquisition_box_key_step_px: int
    display_scale: float
    opencv_threads: int
    command_host: str
    command_port: int
    command_heartbeat_hz: float
    manual_lease_s: float
    manual_pan_rate_rad_s: float
    manual_tilt_rate_rad_s: float
    command_history_capacity: int
    selected_video_stale_timeout_s: float
    tracker_type: str
    box_min_size_px: int
    box_max_fraction: float
    metadata_ports: tuple[int, int, int]
    kp_pan: float
    kp_tilt: float
    deadband_px: float
    max_auto_pan_rate_rad_s: float
    max_auto_tilt_rate_rad_s: float
    auto_pan_slew_rad_s2: float
    auto_tilt_slew_rad_s2: float
    auto_smoothing_alpha: float
    payload_imu_host: str
    payload_imu_port: int
    gyro_initial_enabled: bool
    gyro_buffer_capacity: int
    gyro_max_horizon_s: float
    gyro_max_sample_gap_s: float
    gyro_pan_axis: int
    gyro_pan_sign: int
    gyro_tilt_axis: int
    gyro_tilt_sign: int
    calibration_log: Path
    event_log: Path
    log_queue_capacity: int
    cameras: tuple[CameraConfig, ...]


def _require(mapping: dict[str, Any], key: str, context: str) -> Any:
    if key not in mapping:
        raise TrackerConfigError(f"{context}.{key} is required.")
    return mapping[key]


def load_config(
    path: str | Path,
    project_root: str | Path,
    timing_profile_name: str | None = None,
) -> TrackerConfig:
    """Read tracker.yaml and cross-check its endpoints against network.yaml."""
    root = Path(project_root).resolve()
    from eo_acquisition.timing_profiles import load_timing_profile

    timing_profile = load_timing_profile(root, timing_profile_name)
    try:
        document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        network = yaml.safe_load((root / "config/network.yaml").read_text(encoding="utf-8"))
        gimbal = yaml.safe_load((root / "config/gimbal.yaml").read_text(encoding="utf-8"))
    except OSError as error:
        raise TrackerConfigError(f"could not read tracker/network configuration: {error}") from error
    if not isinstance(document, dict) or not isinstance(document.get("tracker"), dict):
        raise TrackerConfigError("tracker.yaml must contain a top-level tracker mapping.")
    value = document["tracker"]
    interface_version = str(_require(value, "interface_version", "tracker")).strip()
    if not interface_version:
        raise TrackerConfigError("tracker.interface_version must not be empty.")
    video = network["network"]["outbound"]["video"]
    rtp = network["network"]["rtp"]
    host = network["network"]["outbound"]["host"]
    command_channel = network["network"]["inbound"]["command_channel"]
    metadata_ports = tuple(int(network["network"]["outbound"]["video_metadata"][name]["port"])
                           for name in ("cam1_rgb", "cam2_mono", "cam3_mono"))
    cameras: list[CameraConfig] = []
    for camera_id, name in ((1, "cam1_rgb"), (2, "cam2_mono"), (3, "cam3_mono")):
        configured = _require(value["video"], name, "tracker.video")
        expected_port, expected_ssrc = video[name]["port"], rtp["ssrc"][name]
        if configured["host"] != host or configured["port"] != expected_port:
            raise TrackerConfigError(
                f"tracker.video.{name} must match config/network.yaml ({host}:{expected_port}).")
        cameras.append(CameraConfig(camera_id, name, host, expected_port, expected_ssrc))
    box_min = int(_require(value["ui"], "acquisition_box_min_px", "tracker.ui"))
    box_max = int(_require(value["ui"], "acquisition_box_max_px", "tracker.ui"))
    box_initial = int(_require(value["ui"], "acquisition_box_initial_px", "tracker.ui"))
    box_step = int(_require(value["ui"], "acquisition_box_key_step_px", "tracker.ui"))
    if any(number <= 0 or number % 2 for number in (box_min, box_max, box_initial, box_step)):
        raise TrackerConfigError("tracker.ui acquisition-box sizes and key step must be positive even pixels.")
    if not box_min <= box_initial <= box_max <= min(int(value["video"]["width_px"]), int(value["video"]["height_px"])):
        raise TrackerConfigError("tracker.ui acquisition box must satisfy min <= initial <= max <= the image's shorter side.")
    selected = int(_require(value["ui"], "initial_selected_camera", "tracker.ui"))
    if selected not in (1, 2, 3):
        raise TrackerConfigError("tracker.ui.initial_selected_camera must be 1, 2, or 3.")
    opencv_threads = int(_require(value["ui"], "opencv_threads", "tracker.ui"))
    display_scale = float(_require(value["ui"], "display_scale", "tracker.ui"))
    if not 1 <= opencv_threads <= 4:
        raise TrackerConfigError("tracker.ui.opencv_threads must be between 1 and 4.")
    if not math.isfinite(display_scale) or display_scale <= 0:
        raise TrackerConfigError("tracker.ui.display_scale must be finite and positive.")
    bridge = Path(value["native"].get("library_path") or default_bridge_library_path())
    if not bridge.is_absolute():
        bridge = root / bridge
    calibration_log=Path(_require(value["logging"],"calibration_log","tracker.logging"))
    if not calibration_log.is_absolute(): calibration_log=root/calibration_log
    commands = value["commands"]
    tracker = value["tracking"]
    command_host = _require(commands, "host", "tracker.commands")
    command_port = int(_require(commands, "port", "tracker.commands"))
    if command_host != command_channel["bind_host"] or command_port != command_channel["port"]:
        raise TrackerConfigError(
            "tracker.commands host/port must match config/network.yaml inbound.command_channel.")
    heartbeat_hz = float(_require(commands, "heartbeat_hz", "tracker.commands"))
    lease_s = float(_require(commands, "manual_lease_s", "tracker.commands"))
    timeout_s = float(gimbal["gimbal"]["command_safety"]["timeout_s"])
    pan_max = float(gimbal["gimbal"]["rate_command_range"]["pan_rate_rad_s"][1])
    tilt_max = float(gimbal["gimbal"]["rate_command_range"]["tilt_rate_rad_s"][1])
    pan_rate = float(_require(commands, "manual_pan_rate_rad_s", "tracker.commands"))
    tilt_rate = float(_require(commands, "manual_tilt_rate_rad_s", "tracker.commands"))
    command_history_capacity = int(_require(commands, "history_capacity", "tracker.commands"))
    if heartbeat_hz <= 0 or lease_s <= 0 or lease_s >= timeout_s:
        raise TrackerConfigError("manual command lease must be positive and safely below gimbal timeout.")
    if not all(math.isfinite(rate) and 0 < rate <= limit
               for rate, limit in ((pan_rate, pan_max), (tilt_rate, tilt_max))):
        raise TrackerConfigError("manual rates must be finite and within config/gimbal.yaml limits.")
    if command_history_capacity <= 0:
        raise TrackerConfigError("tracker.commands.history_capacity must be positive.")
    stale_timeout = float(_require(value["safety"], "selected_video_stale_timeout_s", "tracker.safety"))
    minimum_stale_timeout_s = 3.0 * timing_profile.camera_period_ms / 1000.0
    if (not math.isfinite(stale_timeout)
            or stale_timeout < minimum_stale_timeout_s
            or stale_timeout >= timeout_s):
        raise TrackerConfigError(
            "tracker.safety.selected_video_stale_timeout_s must be at least three camera periods "
            "and below the gimbal timeout.")
    tracker_type = str(_require(tracker, "algorithm", "tracker.tracking")).lower()
    if tracker_type not in ("csrt", "kcf"):
        raise TrackerConfigError("tracker.tracking.algorithm must be csrt or kcf.")
    kp_pan,kp_tilt=float(tracker["kp_pan"]),float(tracker["kp_tilt"])
    deadband=float(tracker["deadband_px"])
    auto_pan,auto_tilt=float(tracker["max_pan_rate_rad_s"]),float(tracker["max_tilt_rate_rad_s"])
    pan_slew,tilt_slew=float(tracker["pan_slew_rad_s2"]),float(tracker["tilt_slew_rad_s2"])
    smoothing=float(tracker["smoothing_alpha"])
    if not all(math.isfinite(x) and x>=0 for x in (kp_pan,kp_tilt,deadband,auto_pan,auto_tilt,pan_slew,tilt_slew)) or auto_pan>pan_max or auto_tilt>tilt_max or not 0<smoothing<=1:
        raise TrackerConfigError("tracking gains/limits must be finite and automatic limits within gimbal limits.")
    gyro = value["payload_gyro"]
    payload_endpoint = network["network"]["outbound"]["telemetry"]["payload_imu"]
    gyro_host = str(_require(gyro, "host", "tracker.payload_gyro"))
    gyro_port = int(_require(gyro, "port", "tracker.payload_gyro"))
    if gyro_host != host or gyro_port != int(payload_endpoint["port"]):
        raise TrackerConfigError(
            f"tracker.payload_gyro host/port must match config/network.yaml ({host}:{payload_endpoint['port']}).")
    gyro_capacity = int(_require(gyro, "buffer_capacity", "tracker.payload_gyro"))
    gyro_horizon = float(_require(gyro, "max_horizon_s", "tracker.payload_gyro"))
    gyro_gap = float(_require(gyro, "max_sample_gap_s", "tracker.payload_gyro"))
    axes = {"x": 0, "y": 1, "z": 2}
    pan_axis_name = str(_require(gyro, "pan_axis", "tracker.payload_gyro")).lower()
    tilt_axis_name = str(_require(gyro, "tilt_axis", "tracker.payload_gyro")).lower()
    pan_sign = int(_require(gyro, "pan_sign", "tracker.payload_gyro"))
    tilt_sign = int(_require(gyro, "tilt_sign", "tracker.payload_gyro"))
    if gyro_capacity < 2 or not 0 < gyro_gap <= gyro_horizon or gyro_horizon > stale_timeout:
        raise TrackerConfigError(
            "tracker.payload_gyro requires capacity >= 2 and 0 < max_sample_gap_s <= "
            "max_horizon_s <= selected-video stale timeout.")
    if pan_axis_name not in axes or tilt_axis_name not in axes or pan_sign not in (-1, 1) or tilt_sign not in (-1, 1):
        raise TrackerConfigError("tracker.payload_gyro axes must be x/y/z and signs must be -1 or +1.")
    event_log = Path(_require(value["logging"], "event_log", "tracker.logging"))
    if not event_log.is_absolute():
        event_log = root / event_log
    log_capacity = int(_require(value["logging"], "queue_capacity", "tracker.logging"))
    if log_capacity <= 0:
        raise TrackerConfigError("tracker.logging.queue_capacity must be positive.")
    return TrackerConfig(
        interface_version=interface_version, timing_profile=timing_profile.name,
        library_path=bridge,
        width_px=int(value["video"]["width_px"]),
        height_px=int(value["video"]["height_px"]),
        camera_fps_numerator=1000,
        camera_fps_denominator=timing_profile.camera_period_ms,
        payload_type=int(rtp["payload_type"]),
        receive_buffer_bytes=int(value["native"]["receive_buffer_bytes"]),
        receive_timeout_ms=int(value["native"]["receive_timeout_ms"]), selected_camera=selected,
        acquisition_box_min_px=box_min, acquisition_box_max_px=box_max,
        acquisition_box_initial_px=box_initial, acquisition_box_key_step_px=box_step,
        display_scale=display_scale,
        opencv_threads=opencv_threads, command_host=command_host,
        command_port=command_port, command_heartbeat_hz=heartbeat_hz, manual_lease_s=lease_s,
        manual_pan_rate_rad_s=pan_rate, manual_tilt_rate_rad_s=tilt_rate,
        command_history_capacity=command_history_capacity,
        selected_video_stale_timeout_s=stale_timeout,
        tracker_type=tracker_type, box_min_size_px=int(tracker["box_min_size_px"]),
        box_max_fraction=float(tracker["box_max_fraction"]),
        metadata_ports=metadata_ports, kp_pan=kp_pan, kp_tilt=kp_tilt, deadband_px=deadband,
        max_auto_pan_rate_rad_s=auto_pan, max_auto_tilt_rate_rad_s=auto_tilt,
        auto_pan_slew_rad_s2=pan_slew, auto_tilt_slew_rad_s2=tilt_slew,
        auto_smoothing_alpha=smoothing,
        payload_imu_host=gyro_host, payload_imu_port=gyro_port,
        gyro_initial_enabled=bool(_require(gyro, "initial_enabled", "tracker.payload_gyro")),
        gyro_buffer_capacity=gyro_capacity, gyro_max_horizon_s=gyro_horizon,
        gyro_max_sample_gap_s=gyro_gap, gyro_pan_axis=axes[pan_axis_name],
        gyro_pan_sign=pan_sign, gyro_tilt_axis=axes[tilt_axis_name],
        gyro_tilt_sign=tilt_sign,
        calibration_log=calibration_log,
        event_log=event_log, log_queue_capacity=log_capacity,
        cameras=tuple(cameras),
    )
