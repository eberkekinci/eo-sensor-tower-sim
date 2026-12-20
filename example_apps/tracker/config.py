"""Strict, configuration-owned startup parameters for the external tracker."""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Any

import yaml

from eo_runtime.host import default_bridge_library_path
from eo_network.config import telemetry_entries


class TrackerConfigError(ValueError):
    """A tracker configuration is missing, inconsistent, or unsafe."""


@dataclass(frozen=True)
class CameraConfig:
    camera_id: int
    name: str
    host: str
    port: int
    ssrc: int
    monochrome: bool = False        # the camera's catalog output is not "rgb"
    fov_commandable: bool = False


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
    selected_video_stale_timeout_s: float
    tracker_type: str
    box_min_size_px: int
    box_max_fraction: float
    metadata_ports: dict[int, int]  # camera id -> metadata port, carried cameras only
    payload_imu_host: str
    payload_imu_port: int
    gyro_initial_enabled: bool
    gyro_buffer_capacity: int
    event_log: Path
    log_queue_capacity: int
    cameras: tuple[CameraConfig, ...]
    #: The tower this client watches and its port shift (port block x network.port_block_step):
    #: command_port, payload_imu_port and every tower telemetry port already include it.
    tower: str = "tower_a"
    port_shift: int = 0
    #: Prefix of the watched tower's frames in sensor_geometry ("" for the first tower).
    frame_prefix: str = ""


def _require(mapping: dict[str, Any], key: str, context: str) -> Any:
    if key not in mapping:
        raise TrackerConfigError(f"{context}.{key} is required.")
    return mapping[key]


def load_config(
    path: str | Path,
    project_root: str | Path,
    timing_profile_name: str | None = None,
    tower: str | None = None,
) -> TrackerConfig:
    """Read tracker.yaml and cross-check its endpoints against network.yaml.

    `tower` selects one tower of config/towers.yaml (default: the first tower, in
    port block 0). tracker.yaml holds port block 0's ports; a tower in block k gets
    its command and payload IMU ports shifted by k x network.port_block_step.
    """
    root = Path(project_root).resolve()
    from eo_acquisition.timing_profiles import load_timing_profile

    timing_profile = load_timing_profile(root, timing_profile_name)
    try:
        document = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        network = yaml.safe_load((root / "config/network.yaml").read_text(encoding="utf-8"))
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
    from eo_acquisition.config_loader import ConfigError, load_layout, select_tower
    try:
        layout = load_layout(root)
        tower = select_tower(layout, tower) if tower is not None else layout.towers[0]
    except (OSError, ConfigError) as error:
        raise TrackerConfigError(f"could not read the tower layout: {error}") from error
    port_shift = tower.port_block * int(network["network"].get("port_block_step", 1000))
    metadata = network["network"]["outbound"]["video_metadata"]
    cameras: list[CameraConfig] = []
    for name in layout.tower_cameras(tower):
        catalog = layout.cameras[name]
        configured = _require(value["video"], name, "tracker.video")
        expected_port, expected_ssrc = video[name]["port"], rtp["ssrc"][name]
        if configured["host"] != host or configured["port"] != expected_port:
            raise TrackerConfigError(
                f"tracker.video.{name} must match config/network.yaml ({host}:{expected_port}).")
        cameras.append(CameraConfig(
            catalog.camera_id, name, host, expected_port, expected_ssrc,
            monochrome=catalog.section.get("output") != "rgb",
            fov_commandable=bool(catalog.section.get("fov_commandable", False))))
    metadata_ports = {camera.camera_id: int(metadata[camera.name]["port"]) for camera in cameras}
    box_min = int(_require(value["ui"], "acquisition_box_min_px", "tracker.ui"))
    box_max = int(_require(value["ui"], "acquisition_box_max_px", "tracker.ui"))
    box_initial = int(_require(value["ui"], "acquisition_box_initial_px", "tracker.ui"))
    box_step = int(_require(value["ui"], "acquisition_box_key_step_px", "tracker.ui"))
    if any(number <= 0 or number % 2 for number in (box_min, box_max, box_initial, box_step)):
        raise TrackerConfigError("tracker.ui acquisition-box sizes and key step must be positive even pixels.")
    if not box_min <= box_initial <= box_max <= min(int(value["video"]["width_px"]), int(value["video"]["height_px"])):
        raise TrackerConfigError("tracker.ui acquisition box must satisfy min <= initial <= max <= the image's shorter side.")
    selected = int(_require(value["ui"], "initial_selected_camera", "tracker.ui"))
    carried = [camera.camera_id for camera in cameras]
    if selected not in carried:
        raise TrackerConfigError(
            f"tracker.ui.initial_selected_camera is {selected}, but {tower.name} carries cameras "
            f"{carried} ({', '.join(camera.name for camera in cameras)}).")
    opencv_threads = int(_require(value["ui"], "opencv_threads", "tracker.ui"))
    display_scale = float(_require(value["ui"], "display_scale", "tracker.ui"))
    if not 1 <= opencv_threads <= 4:
        raise TrackerConfigError("tracker.ui.opencv_threads must be between 1 and 4.")
    if not math.isfinite(display_scale) or display_scale <= 0:
        raise TrackerConfigError("tracker.ui.display_scale must be finite and positive.")
    bridge = Path(value["native"].get("library_path") or default_bridge_library_path())
    if not bridge.is_absolute():
        bridge = root / bridge
    commands = value["commands"]
    tracker = value["tracking"]
    command_host = _require(commands, "host", "tracker.commands")
    command_port = int(_require(commands, "port", "tracker.commands"))
    if command_host != command_channel["bind_host"] or command_port != command_channel["port"]:
        raise TrackerConfigError(
            "tracker.commands host/port must match config/network.yaml inbound.command_channel.")
    timeout_s = float(tower.resolved["command_safety"]["timeout_s"])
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
    gyro = value["payload_gyro"]
    payload_endpoint = telemetry_entries(network["network"])["payload_imu"]
    gyro_host = str(_require(gyro, "host", "tracker.payload_gyro"))
    gyro_port = int(_require(gyro, "port", "tracker.payload_gyro"))
    if gyro_host != host or gyro_port != int(payload_endpoint["port"]):
        raise TrackerConfigError(
            f"tracker.payload_gyro host/port must match config/network.yaml ({host}:{payload_endpoint['port']}).")
    gyro_capacity = int(_require(gyro, "buffer_capacity", "tracker.payload_gyro"))
    if gyro_capacity < 2:
        raise TrackerConfigError("tracker.payload_gyro.buffer_capacity must be at least 2.")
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
        command_port=command_port + port_shift,
        selected_video_stale_timeout_s=stale_timeout,
        tracker_type=tracker_type, box_min_size_px=int(tracker["box_min_size_px"]),
        box_max_fraction=float(tracker["box_max_fraction"]),
        metadata_ports=metadata_ports,
        payload_imu_host=gyro_host, payload_imu_port=gyro_port + port_shift,
        gyro_initial_enabled=bool(_require(gyro, "initial_enabled", "tracker.payload_gyro")),
        gyro_buffer_capacity=gyro_capacity,
        event_log=event_log, log_queue_capacity=log_capacity,
        cameras=tuple(cameras),
        tower=tower.name, port_shift=port_shift, frame_prefix=tower.frame_prefix,
    )
