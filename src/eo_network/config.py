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
#: How a BGRA camera buffer goes on the wire; follows the camera's catalog `output`.
SOURCE_FORMATS: Final = ("bgra8_color", "bgra8_mono")
#: Debug-only truth stream (scene Supervisor -> oracle tracker). Optional; the tower
#: never opens it, and run_example.py --truth-stream is its only switch.
SCENE_TRUTH_CHANNEL: Final = "scene_truth"

REQUIRED_TELEMETRY_STREAMS: Final = (
    dt.STREAM_PAYLOAD_IMU, dt.STREAM_VEHICLE_IMU, dt.STREAM_LRF,
    dt.STREAM_PAN_TILT, "gimbal_state", "sensor_geometry",
)
#: `network.outbound.telemetry.vehicle`: one per vehicle, shared by every tower. A
#: custom protocol's extra channels (`extra_channels()`) are vehicle entries too.
VEHICLE_TELEMETRY_STREAMS: Final = (dt.STREAM_VEHICLE_IMU, "sensor_geometry", SCENE_TRUTH_CHANNEL)
#: `network.outbound.telemetry.tower`: one set per tower, shifted by its port block.
TOWER_TELEMETRY_STREAMS: Final = (dt.STREAM_PAYLOAD_IMU, dt.STREAM_LRF, dt.STREAM_PAN_TILT,
                                  "gimbal_state")
#: Vehicle streams sent to every tower's port block: on the vehicle port and, for
#: each further tower, on that port shifted by its block, so every tower's clients
#: receive them on a port of their own. vehicle_imu copies are the same datagrams;
#: each block's sensor_geometry carries that tower's own frame tree.
COPIED_VEHICLE_STREAMS: Final = (dt.STREAM_VEHICLE_IMU, "sensor_geometry")
#: The order streams are listed (and their senders built) in, whatever the file's order.
TELEMETRY_ORDER: Final = (*REQUIRED_TELEMETRY_STREAMS, SCENE_TRUTH_CHANNEL)
_TELEMETRY_SECTIONS: Final = ("vehicle", "tower")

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
class TowerPorts:
    """One tower's ports: its telemetry, tracker command channel and OP1 port."""

    block: int
    telemetry: dict[str, Endpoint]
    command_port: int
    operator_port: int
    #: The debug scene_truth copy carrying this tower's sensor head (the vehicle
    #: scene_truth port shifted by the block); None without a scene_truth entry.
    scene_truth: Endpoint | None = None
    #: Where this tower's clients receive the copied vehicle streams
    #: (`COPIED_VEHICLE_STREAMS`): the vehicle ports shifted by the block.
    vehicle: dict[str, Endpoint] = field(default_factory=dict)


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
    #: Port offset between consecutive tower port blocks (`network.port_block_step`).
    port_block_step: int = 1000

    def tower_ports(self, block: int, operator_port: int) -> TowerPorts:
        """The ports of the tower in port block `block` (0 keeps the file's ports).

        `operator_port` is port block 0's OP1 port from config/operator.json.
        """
        shift = block * self.port_block_step

        def shifted(port: int, where: str) -> int:
            return _port(port + shift, f"{where} in port block {block}")
        telemetry = {name: Endpoint(endpoint.host, shifted(endpoint.port,
                                                          f"network.outbound.telemetry.tower.{name}"))
                     for name, endpoint in self.telemetry.items() if name in TOWER_TELEMETRY_STREAMS}
        truth = self.telemetry.get(SCENE_TRUTH_CHANNEL)
        vehicle = {name: Endpoint(endpoint.host, shifted(endpoint.port,
                                                         f"network.outbound.telemetry.vehicle.{name}"))
                   for name, endpoint in self.telemetry.items() if name in COPIED_VEHICLE_STREAMS}
        return TowerPorts(block, telemetry,
                          shifted(self.command_channel.port, "network.inbound.command_channel.port"),
                          shifted(operator_port, "config/operator.json port"),
                          None if truth is None else Endpoint(truth.host, shifted(
                              truth.port, f"network.outbound.telemetry.vehicle.{SCENE_TRUTH_CHANNEL}")),
                          vehicle)

    def video_for_camera_id(self, camera_id: int) -> VideoStreamSettings | None:
        for settings in self.video.values():
            if settings.camera_id == camera_id:
                return settings
        return None


def telemetry_entries(network: Mapping[str, Any]) -> dict[str, Mapping[str, Any]]:
    """Every `network.outbound.telemetry` entry by stream name, with port block 0's
    ports, in `TELEMETRY_ORDER`. `network` is the document's `network` mapping.

    For clients that read config/network.yaml directly: the file groups the
    streams into `vehicle` and `tower` sections.
    """
    section = _require(_require(network, "outbound", "network"), "telemetry", "network.outbound")
    if not isinstance(section, Mapping) or set(section) != set(_TELEMETRY_SECTIONS):
        raise NetworkConfigError(
            "network.outbound.telemetry must have exactly the sections 'vehicle' (one per vehicle) "
            f"and 'tower' (one set per tower), got {sorted(section) if isinstance(section, Mapping) else section!r}.")
    entries: dict[str, Mapping[str, Any]] = {}
    for group in _TELEMETRY_SECTIONS:
        streams = section[group]
        if not isinstance(streams, Mapping):
            raise NetworkConfigError(f"network.outbound.telemetry.{group}: must be a mapping.")
        for name, entry in streams.items():
            if (name in TOWER_TELEMETRY_STREAMS) != (group == "tower"):
                raise NetworkConfigError(
                    f"network.outbound.telemetry.{group}.{name}: not a {group} stream; tower "
                    f"streams are {list(TOWER_TELEMETRY_STREAMS)}, every other entry is a vehicle stream.")
            if not isinstance(entry, Mapping):
                raise NetworkConfigError(f"network.outbound.telemetry.{group}.{name}: must be a mapping.")
            entries[name] = entry
    # The standard streams in TELEMETRY_ORDER, then any extra channels in file order.
    order = {name: index for index, name in enumerate(TELEMETRY_ORDER)}
    return dict(sorted(entries.items(), key=lambda item: order.get(item[0], len(order))))


def telemetry_where(name: str) -> str:
    """The config/network.yaml key of one telemetry stream's entry."""
    group = "tower" if name in TOWER_TELEMETRY_STREAMS else "vehicle"
    return f"network.outbound.telemetry.{group}.{name}"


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
    telemetry_section = telemetry_entries(root)
    ssrc_section = _require(rtp, "ssrc", "network.rtp")
    block_step = _positive_int(root.get("port_block_step", 1000), "network.port_block_step")

    # Every camera a tower carries streams (all three when no camera set is given).
    carried = REQUIRED_VIDEO_STREAMS if cameras is None else tuple(
        name for name in REQUIRED_VIDEO_STREAMS if name in cameras)
    missing = [name for name in carried if name not in video_section]
    if missing:
        raise NetworkConfigError(
            f"network.outbound.video is missing camera stream(s) "
            f"{', '.join(missing)}. Every camera a tower carries streams "
            f"(docs/reference/requirements.md §2); a carried camera cannot be omitted here."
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

    for name in carried:
        camera_id = REQUIRED_VIDEO_STREAMS.index(name) + 1
        entry = video_section[name]
        where = f"network.outbound.video.{name}"
        if not _bool(entry.get("enabled", True), f"{where}.enabled"):
            raise NetworkConfigError(
                f"{where}.enabled must remain true. Every carried camera streams "
                f"(docs/reference/requirements.md)."
            )
        port = claim(_port(_require(entry, "port", where), where), where)
        metadata_where = f"network.outbound.video_metadata.{name}"
        metadata_entry = _require(metadata_section, name, "network.outbound.video_metadata")
        metadata_port = claim(
            _port(_require(metadata_entry, "port", metadata_where), metadata_where),
            metadata_where)
        metadata_enabled = _bool(
            metadata_entry.get("enabled", True), f"{metadata_where}.enabled")
        configured_format = entry.get("source_format")
        if configured_format is not None and configured_format not in SOURCE_FORMATS:
            raise NetworkConfigError(
                f"{where}.source_format must be one of {list(SOURCE_FORMATS)}, got {configured_format!r}.")
        source_format = str(configured_format or "bgra8_color")

        width_px, height_px = dt.FROZEN_CAMERA_RESOLUTION_PX
        fps_numerator, fps_denominator = 25, 1
        if cameras is not None:
            camera = cameras.get(name)
            if camera is None:
                raise NetworkConfigError(
                    f"{where}: camera {name!r} is configured for the network but is not "
                    f"present in the acquisition camera configuration."
                )
            # The wire colour follows the catalog's `output`; an explicit
            # source_format is optional and must agree with it.
            derived = "bgra8_color" if camera.output == "rgb" else "bgra8_mono"
            if configured_format is not None and configured_format != derived:
                raise NetworkConfigError(
                    f"{where}.source_format is {configured_format!r}, but camera {name!r} has "
                    f"output {camera.output!r} in config/sensors.yaml, which streams as {derived!r}. "
                    f"Remove source_format (it follows output) or make the two agree.")
            source_format = derived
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

    missing = [telemetry_where(name) for name in REQUIRED_TELEMETRY_STREAMS
               if name not in telemetry_section]
    if missing:
        raise NetworkConfigError(
            f"network.outbound.telemetry is missing required stream(s) "
            f"{', '.join(missing)}. The network interface requires payload IMU, vehicle IMU, LRF, "
            f"joint state, gimbal state and sensor geometry on the network."
        )
    telemetry: dict[str, Endpoint] = {}
    telemetry_enabled: set[str] = set()
    for name, entry in telemetry_section.items():
        where = telemetry_where(name)
        port = claim(_port(_require(entry, "port", where), where), where)
        telemetry[name] = Endpoint(host, port)
        if _bool(entry.get("enabled", True), f"{where}.enabled"):
            telemetry_enabled.add(name)

    where = "network.outbound.telemetry.vehicle.sensor_geometry.period_s"
    geometry_period_s = _require(telemetry_section["sensor_geometry"], "period_s",
                                 "network.outbound.telemetry.vehicle.sensor_geometry")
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
        port_block_step=block_step,
    )


def port_table(network: NetworkConfig, blocks: tuple[int, ...],
               operator_port: int) -> dict[int, TowerPorts]:
    """Every tower's ports by port block, refusing any port used twice.

    Checked across the carried cameras' video and metadata ports, the vehicle
    telemetry and, per tower, its telemetry, copied vehicle streams, tracker
    command channel and OP1 port (`operator_port` is block 0's, from config/operator.json).
    """
    owners: dict[int, str] = {}

    def claim(port: int, owner: str) -> None:
        if port in owners:
            raise NetworkConfigError(
                f"port {port} is assigned to both {owners[port]} and {owner}. Every stream and "
                f"input needs its own port; change the port or network.port_block_step.")
        owners[port] = owner
    for name, settings in network.video.items():
        claim(settings.endpoint.port, f"network.outbound.video.{name}")
        claim(settings.metadata_endpoint.port, f"network.outbound.video_metadata.{name}")
    for name, endpoint in network.telemetry.items():
        if name not in TOWER_TELEMETRY_STREAMS:
            claim(endpoint.port, telemetry_where(name))
    table = {}
    for block in blocks:
        ports = network.tower_ports(block, operator_port)
        for name, endpoint in ports.telemetry.items():
            claim(endpoint.port, f"{telemetry_where(name)} (port block {block})")
        claim(ports.command_port, f"network.inbound.command_channel.port (port block {block})")
        claim(ports.operator_port, f"config/operator.json port (port block {block})")
        if block and ports.scene_truth is not None:   # block 0's is the vehicle entry, claimed above
            claim(ports.scene_truth.port, f"{telemetry_where(SCENE_TRUTH_CHANNEL)} (port block {block})")
        for name, endpoint in ports.vehicle.items():
            if block:                                  # block 0's are the vehicle entries
                claim(endpoint.port, f"{telemetry_where(name)} copy (port block {block})")
        table[block] = ports
    return table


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
