'Typed, validated view of `config/network.yaml`.'

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Final, Mapping

import yaml

from eo_acquisition import device_table as dt
from eo_runtime.host import default_bridge_library_path

from .rtp_clock import RTP_TIMESTAMP_MODULUS, RtpClock

#: Streams that must be present in `network.outbound`. These are exactly the

#: not a silently skipped stream.
REQUIRED_VIDEO_STREAMS: Final = dt.CAMERA_NAMES
#: Debug-only truth stream (scene Supervisor -> oracle tracker). Optional; the tower
#: never opens it, and run_example.py --truth-stream is its only switch.
SCENE_TRUTH_CHANNEL: Final = "scene_truth"

REQUIRED_TELEMETRY_STREAMS: Final = (
    dt.STREAM_PAYLOAD_IMU, dt.STREAM_VEHICLE_IMU, dt.STREAM_LRF,
    dt.STREAM_PAN_TILT, "gimbal_state", "sensor_geometry",
)

#: Ports below this are privileged on POSIX and are never a deliberate choice here.
MIN_USER_PORT: Final = 1024
MAX_PORT: Final = 65535


class NetworkConfigError(ValueError):
    """Raised when `config/network.yaml` cannot be used as written."""


@dataclass(frozen=True)
class Endpoint:
    """One host/port destination."""

    host: str
    port: int

    def __str__(self) -> str:
        return f"{self.host}:{self.port}"


@dataclass(frozen=True)
class VideoStreamSettings:
    """One outbound camera stream."""

    stream: str
    camera_id: int
    endpoint: Endpoint
    metadata_endpoint: Endpoint
    metadata_enabled: bool
    source_format: str
    ssrc: int
    width_px: int
    height_px: int
    fps_numerator: int
    fps_denominator: int


@dataclass(frozen=True)
class CommandChannelSettings:
    """The single inbound movement-command stream."""

    bind_host: str
    port: int
    receive_timeout_ms: int
    max_datagram_bytes: int
    queue_capacity: int
    validate_crc: bool


@dataclass(frozen=True)
class NetworkConfig:
    'Everything EO needs, validated.'

    enabled: bool
    backend: str
    backend_settings: dict[str, Any]
    protocol: str
    command_protocol: str
    path_mtu_bytes: int
    send_buffer_bytes: int
    receive_buffer_bytes: int
    clock: RtpClock
    payload_type: int
    epoch_policy: str
    wrap_handling: str
    video: dict[str, VideoStreamSettings]
    telemetry: dict[str, Endpoint]
    telemetry_enabled: frozenset[str]
    command_channel: CommandChannelSettings
    diagnostics_capacity: int
    diagnostics_echo: bool
    stats_interval_s: float
    #: Simulation seconds between sensor_geometry messages; the data is static,
    #: so the repeat only lets late or restarted clients pick it up.
    sensor_geometry_period_s: float = 1.0

    def video_for_camera_id(self, camera_id: int) -> VideoStreamSettings | None:
        for settings in self.video.values():
            if settings.camera_id == camera_id:
                return settings
        return None


def _require(mapping: Mapping[str, Any], key: str, where: str) -> Any:
    if key not in mapping:
        raise NetworkConfigError(
            f"{where}: required key {key!r} is missing. Present keys: "
            f"{', '.join(sorted(map(str, mapping))) or '(none)'}."
        )
    return mapping[key]


def _port(value: Any, where: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise NetworkConfigError(f"{where}: port must be an integer, got {value!r}.")
    if not MIN_USER_PORT <= value <= MAX_PORT:
        raise NetworkConfigError(
            f"{where}: port {value} is outside the usable range "
            f"{MIN_USER_PORT}..{MAX_PORT}. Ports below {MIN_USER_PORT} require "
            f"privilege and are never intended here."
        )
    return value


def _positive_int(value: Any, where: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise NetworkConfigError(f"{where}: expected a positive integer, got {value!r}.")
    return value


def _bool(value: Any, where: str) -> bool:
    if not isinstance(value, bool):
        raise NetworkConfigError(f"{where}: expected true or false, got {value!r}.")
    return value


def build_network_config(document: Mapping[str, Any],
                         cameras: Mapping[str, Any] | None = None) -> NetworkConfig:
    """Validate a parsed `network.yaml` document.

    `cameras` is the camera section of the acquisition configuration. When
    supplied, geometry and frame rate are cross-checked against it rather than
    trusted; see the module docstring.
    """
    root = _require(document, "network", "config/network.yaml")
    if not isinstance(root, Mapping):
        raise NetworkConfigError("config/network.yaml: `network` must be a mapping.")

    enabled = bool(root.get("enabled", False))
    backend = str(_require(root, "backend", "network"))
    backend_settings = dict((root.get("backends") or {}).get(backend) or {})

    # The protocol seam. Absent keys mean the project default, so an existing
    # configuration file keeps working unchanged and keeps producing EOT1 bytes.
    # The names are only resolved to classes here — loading happens at startup in
    # the controller, which reports an unimportable protocol with its config key.
    protocol = str(root.get("protocol", "eot1"))
    command_protocol = str(root.get("command_protocol", protocol))

    transport = _require(root, "transport", "network")
    path_mtu = _positive_int(_require(transport, "path_mtu_bytes", "network.transport"),
                             "network.transport.path_mtu_bytes")
    if path_mtu < 576:
        raise NetworkConfigError(
            f"network.transport.path_mtu_bytes is {path_mtu}; IPv4 requires every host to "
            f"accept at least 576 bytes, and an MTU below that cannot carry a useful "
            f"RFC 4175 packet."
        )
    send_buffer = int(transport.get("send_buffer_bytes", 0) or 0)
    receive_buffer = int(transport.get("receive_buffer_bytes", 0) or 0)

    rtp = _require(root, "rtp", "network")
    clock_rate = _positive_int(_require(rtp, "clock_rate_hz", "network.rtp"),
                               "network.rtp.clock_rate_hz")
    epoch_offset = int(rtp.get("epoch_offset_ticks", 0) or 0)
    if not 0 <= epoch_offset < RTP_TIMESTAMP_MODULUS:
        raise NetworkConfigError(
            f"network.rtp.epoch_offset_ticks must fit an unsigned 32-bit RTP timestamp "
            f"(0..{RTP_TIMESTAMP_MODULUS - 1}), got {epoch_offset}."
        )
    clock = RtpClock(clock_rate, epoch_offset)
    payload_type = _require(rtp, "payload_type", "network.rtp")
    if not isinstance(payload_type, int) or not 96 <= payload_type <= 127:
        raise NetworkConfigError(
            f"network.rtp.payload_type must be a dynamic RTP payload type in 96..127, "
            f"got {payload_type!r}. RFC 3551 reserves 0..95."
        )

    outbound = _require(root, "outbound", "network")
    host = str(_require(outbound, "host", "network.outbound"))
    video_section = _require(outbound, "video", "network.outbound")
    metadata_section = _require(outbound, "video_metadata", "network.outbound")
    telemetry_section = _require(outbound, "telemetry", "network.outbound")
    ssrc_section = _require(rtp, "ssrc", "network.rtp")

    missing = [name for name in REQUIRED_VIDEO_STREAMS if name not in video_section]
    if missing:
        raise NetworkConfigError(
            f"network.outbound.video is missing required camera stream(s) "
            f"{', '.join(missing)}. All three cameras stream simultaneously "
            f"(docs/reference/requirements.md §2); a camera cannot be omitted here."
        )

    video: dict[str, VideoStreamSettings] = {}
    used_ports: dict[int, str] = {}

    def claim(port: int, owner: str) -> int:
        if port in used_ports:
            raise NetworkConfigError(
                f"port {port} is assigned to both {used_ports[port]} and {owner}. Every "
                f"stream is independent and needs its own port."
            )
        used_ports[port] = owner
        return port

    for camera_id, name in enumerate(REQUIRED_VIDEO_STREAMS, start=1):
        entry = video_section[name]
        where = f"network.outbound.video.{name}"
        if not _bool(entry.get("enabled", True), f"{where}.enabled"):
            raise NetworkConfigError(
                f"{where}.enabled must remain true. All three cameras stream "
                f"simultaneously (docs/reference/requirements.md)."
            )
        port = claim(_port(_require(entry, "port", where), where), where)
        metadata_where = f"network.outbound.video_metadata.{name}"
        metadata_entry = _require(metadata_section, name, "network.outbound.video_metadata")
        metadata_port = claim(
            _port(_require(metadata_entry, "port", metadata_where), metadata_where),
            metadata_where)
        metadata_enabled = _bool(
            metadata_entry.get("enabled", True), f"{metadata_where}.enabled")
        source_format = str(entry.get("source_format", "bgra8_color"))

        width_px, height_px = dt.FROZEN_CAMERA_RESOLUTION_PX
        fps_numerator, fps_denominator = 25, 1
        if cameras is not None:
            camera = cameras.get(name)
            if camera is None:
                raise NetworkConfigError(
                    f"{where}: camera {name!r} is configured for the network but is not "
                    f"present in the acquisition camera configuration."
                )
            width_px = camera.width_px
            height_px = camera.height_px
            period_ms = camera.sampling_period_ms
            if period_ms <= 0:
                raise NetworkConfigError(
                    f"{where}: camera {name!r} has a non-positive sampling period.")
            # RFC 4175 declares a frame rate on the wire, so it must equal the
            # actual sampling cadence rather than a hard-coded 25.
            fps_numerator, fps_denominator = 1000, int(period_ms)
        if width_px % 2 != 0:
            raise NetworkConfigError(
                f"{where}: width {width_px} is odd. A YCbCr 4:2:2 pgroup covers exactly "
                f"two pixels and RFC 4175 never splits one, so the width must be even."
            )

        ssrc = _require(ssrc_section, name, "network.rtp.ssrc")
        if not isinstance(ssrc, int) or not 0 <= ssrc < RTP_TIMESTAMP_MODULUS:
            raise NetworkConfigError(
                f"network.rtp.ssrc.{name} must be an unsigned 32-bit value, got {ssrc!r}.")

        video[name] = VideoStreamSettings(
            stream=name, camera_id=camera_id, endpoint=Endpoint(host, port),
            metadata_endpoint=Endpoint(host, metadata_port),
            metadata_enabled=metadata_enabled, source_format=source_format,
            ssrc=ssrc, width_px=width_px, height_px=height_px,
            fps_numerator=fps_numerator, fps_denominator=fps_denominator,
        )

    distinct_ssrc = {settings.ssrc for settings in video.values()}
    if len(distinct_ssrc) != len(video):
        raise NetworkConfigError(
            "network.rtp.ssrc values must be distinct per camera; a shared SSRC makes two "
            "streams indistinguishable to a receiver that sees both."
        )

    missing = [name for name in REQUIRED_TELEMETRY_STREAMS if name not in telemetry_section]
    if missing:
        raise NetworkConfigError(
            f"network.outbound.telemetry is missing required stream(s) "
            f"{', '.join(missing)}. The network interface requires payload IMU, vehicle IMU, LRF, "
            f"joint state, gimbal state and sensor geometry on the network."
        )
    telemetry: dict[str, Endpoint] = {}
    telemetry_enabled: set[str] = set()
    for name, entry in telemetry_section.items():
        if not isinstance(entry, Mapping):
            raise NetworkConfigError(
                f"network.outbound.telemetry.{name}: must be a mapping."
            )
        where = f"network.outbound.telemetry.{name}"
        port = claim(_port(_require(entry, "port", where), where), where)
        telemetry[name] = Endpoint(host, port)
        if _bool(entry.get("enabled", True), f"{where}.enabled"):
            telemetry_enabled.add(name)

    where = "network.outbound.telemetry.sensor_geometry.period_s"
    geometry_period_s = _require(telemetry_section["sensor_geometry"], "period_s",
                                 "network.outbound.telemetry.sensor_geometry")
    if (isinstance(geometry_period_s, bool) or not isinstance(geometry_period_s, (int, float))
            or not math.isfinite(geometry_period_s) or not 0.1 <= geometry_period_s <= 60.0):
        raise NetworkConfigError(f"{where}: must be a number of seconds in 0.1..60.")

    inbound = _require(root, "inbound", "network")
    channel = _require(inbound, "command_channel", "network.inbound")
    where = "network.inbound.command_channel"
    command_channel = CommandChannelSettings(
        bind_host=str(_require(channel, "bind_host", where)),
        port=_port(_require(channel, "port", where), where),
        receive_timeout_ms=_positive_int(
            channel.get("receive_timeout_ms", 100), f"{where}.receive_timeout_ms"),
        max_datagram_bytes=_positive_int(
            channel.get("max_datagram_bytes", 1024), f"{where}.max_datagram_bytes"),
        queue_capacity=_positive_int(
            channel.get("queue_capacity", 64), f"{where}.queue_capacity"),
        validate_crc=bool(channel.get("validate_crc", True)),
    )

    diagnostics = root.get("diagnostics") or {}
    return NetworkConfig(
        enabled=enabled, backend=backend, backend_settings=backend_settings,
        protocol=protocol, command_protocol=command_protocol,
        path_mtu_bytes=path_mtu, send_buffer_bytes=send_buffer,
        receive_buffer_bytes=receive_buffer, clock=clock, payload_type=payload_type,
        epoch_policy=str(rtp.get("epoch_policy", "simulation_zero")),
        wrap_handling=str(rtp.get("wrap_handling", "modulo_2_32_unwrap_at_consumer")),
        video=video, telemetry=telemetry,
        telemetry_enabled=frozenset(telemetry_enabled),
        command_channel=command_channel,
        diagnostics_capacity=int(diagnostics.get("capacity", 4096)),
        diagnostics_echo=bool(diagnostics.get("echo", False)),
        stats_interval_s=float(diagnostics.get("stats_interval_s", 1.0)),
        sensor_geometry_period_s=float(geometry_period_s),
    )


def load_network_config(project_root: Path,
                        cameras: Mapping[str, Any] | None = None) -> NetworkConfig:
    """Load and validate `config/network.yaml` under `project_root`."""
    path = Path(project_root) / "config" / "network.yaml"
    if not path.exists():
        raise NetworkConfigError(
            f"network configuration not found at {path}. The network runtime requires it; see "
            f"docs/tutorials/build-a-control-client.md."
        )
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise NetworkConfigError(f"{path} is not valid YAML: {error}") from error
    if not isinstance(document, Mapping):
        raise NetworkConfigError(f"{path} must contain a mapping at the top level.")
    config = build_network_config(document, cameras)
    if config.backend == "udp_rtp":
        settings = dict(config.backend_settings)
        library = Path(settings.get("library_path") or default_bridge_library_path()).expanduser()
        settings["library_path"] = str(library if library.is_absolute() else Path(project_root).resolve() / library)
        config = replace(config, backend_settings=settings)
    return config
