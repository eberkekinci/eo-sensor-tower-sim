'Adapters from internal sample types onto the network. Nothing else.'

from __future__ import annotations

import threading
from dataclasses import dataclass, field
from typing import Any, Final, Iterable, Mapping, Sequence

from eo_acquisition import device_table as dt
from eo_acquisition.diagnostics import DiagnosticLog
from eo_acquisition.samples import PIXEL_FORMAT_BGRA8, PIXEL_FORMAT_GRAY8
from eo_pipeline.consumers import ConsumerBase

from . import protocol as proto
from .backends import (
    SOURCE_BGRA8_COLOR,
    SOURCE_BGRA8_MONO,
    SOURCE_GRAY8,
    DatagramSender,
    TransportBackend,
    TransportStats,
    VideoSender,
    VideoStreamConfig,
)
from .config import Endpoint, NetworkConfig, VideoStreamSettings, telemetry_where
from .protocols.eot1 import (  # re-exported: the EOT1 enum tables live with EOT1 now
    LIMIT_STATE_CODES,
    SAFETY_STATE_CODES,
    UNKNOWN_ENUM_CODE,
    verify_enum_coverage,
)
from .rtp_clock import RtpClock, sim_time_ns

EVENT_SEND_ERROR: Final = "network_send_error"
EVENT_STREAM_OPENED: Final = "network_stream_opened"

#: Which cameras carry a commandable FOV. Camera 3 is fixed for a whole run
#: (`docs/reference/requirements.md` §2), so its metadata always reports the configured
#: fixed value rather than a live one.
COMMANDABLE_FOV_CAMERA_IDS: Final = (1, 2)

__all__ = [
    "ActiveFovRegistry", "ChannelRouter", "FanOutSender", "GimbalStateSender", "NetworkOutputs",
    "TelemetrySender", "VideoStreamSender", "build_network_outputs",
    "LIMIT_STATE_CODES", "SAFETY_STATE_CODES", "UNKNOWN_ENUM_CODE",
    "verify_enum_coverage", "TELEMETRY_RECORD_KINDS", "GIMBAL_STATE_STREAM",
    "SENSOR_GEOMETRY_STREAM", "SensorGeometrySample", "SensorGeometrySender",
]


class ActiveFovRegistry:
    'The current active horizontal FOV of each camera, in radians.'

    def __init__(self, initial: Mapping[str, float]) -> None:
        self._lock = threading.Lock()
        self._fov: dict[str, float] = dict(initial)

    def set(self, stream: str, fov_rad: float) -> None:
        with self._lock:
            self._fov[stream] = fov_rad

    def get(self, stream: str) -> float:
        with self._lock:
            return self._fov[stream]

    def snapshot(self) -> dict[str, float]:
        with self._lock:
            return dict(self._fov)


class ChannelRouter:
    """Named datagram destinations a protocol may address by name.

    A protocol that keeps the standard one-stream-one-port layout never uses
    this: its datagrams carry `channel=None` and go to the stream's own socket.
    A protocol that declares extra channels from `extra_channels()` gets them
    opened at startup and addresses them here by name.
    """

    def __init__(self, senders: Mapping[str, DatagramSender] | None = None) -> None:
        self._senders: dict[str, DatagramSender] = dict(senders or {})

    def add(self, channel: str, sender: DatagramSender) -> None:
        self._senders[channel] = sender

    def get(self, channel: str) -> DatagramSender:
        try:
            return self._senders[channel]
        except KeyError:
            raise ValueError(
                f"the protocol addressed channel {channel!r}, which has no endpoint. "
                f"Declare it from the protocol's extra_channels() and add it under "
                f"network.outbound.telemetry.vehicle in config/network.yaml. Known channels: "
                f"{', '.join(sorted(self._senders)) or '(none)'}."
            ) from None

    def __contains__(self, channel: str) -> bool:
        return channel in self._senders

    def close(self) -> None:
        for sender in self._senders.values():
            sender.close()


class FanOutSender:
    """One stream's datagrams sent unchanged to several endpoints, in order.

    vehicle_imu is encoded once and sent to the vehicle port and to each further
    tower's shifted port.
    """

    def __init__(self, senders: Sequence[DatagramSender]) -> None:
        self.senders = tuple(senders)

    def send(self, data: bytes) -> None:
        for sender in self.senders:
            sender.send(data)

    def stats(self) -> TransportStats:
        parts = [sender.stats() for sender in self.senders]
        return TransportStats(packets=sum(p.packets for p in parts), bytes=sum(p.bytes for p in parts),
                              errors=sum(p.errors for p in parts))

    def close(self) -> None:
        for sender in self.senders:
            sender.close()


def _default_protocol() -> proto.TelemetryProtocol:
    """EOT1, so a sender constructed without a protocol behaves exactly as before."""
    from .protocols.eot1 import Eot1TelemetryProtocol
    return Eot1TelemetryProtocol()


def _dispatch(protocol: proto.TelemetryProtocol, record: proto.TelemetryRecord,
              default: DatagramSender, router: ChannelRouter) -> int:
    """Encode one record and send each datagram on its channel.

    A protocol that falls off the end of `encode` returns `None`, which is the
    likeliest mistake in a partial implementation and would otherwise surface as
    `'NoneType' object is not iterable` once per sample, 125 times a second. It
    is caught here and named, along with both legitimate alternatives.
    """
    datagrams = protocol.encode(record)
    if datagrams is None:
        raise ValueError(
            f"{proto.describe(protocol)}.encode() returned None for a "
            f"{record.kind!r} record on stream {record.stream!r}. An encoder must "
            f"return an iterable of Datagram: return () to transmit nothing on "
            f"this stream, or super().encode(record) to keep the project's EOT1 "
            f"encoding for records this protocol does not handle. See "
            f"docs/how-to/custom-codecs.md §2."
        )
    sent = 0
    for datagram in datagrams:
        target = default if datagram.channel is None else router.get(datagram.channel)
        target.send(datagram.payload)
        sent += 1
    return sent


def _source_format_for(sample: Any, settings: VideoStreamSettings) -> str:
    "Pick the wire conversion from the sample's actual pixel format."
    pixel_format = getattr(sample, "pixel_format", PIXEL_FORMAT_BGRA8)
    if pixel_format == PIXEL_FORMAT_GRAY8:
        return SOURCE_GRAY8
    if pixel_format != PIXEL_FORMAT_BGRA8:
        raise ValueError(
            f"{settings.stream}: cannot send pixel format {pixel_format!r} on the "
            f"network. Supported: {PIXEL_FORMAT_BGRA8}, {PIXEL_FORMAT_GRAY8}."
        )
    # A BGRA buffer becomes colour or monochrome according to the camera's role.
    return SOURCE_BGRA8_MONO if settings.source_format == "bgra8_mono" else SOURCE_BGRA8_COLOR


class VideoStreamSender(ConsumerBase):
    'One camera: RFC 4175 video plus its own metadata datagram.'

    def __init__(self, settings: VideoStreamSettings, video: VideoSender,
                 metadata: DatagramSender | None, clock: RtpClock, payload_type: int,
                 fov: ActiveFovRegistry, diagnostics: DiagnosticLog,
                 telemetry_protocol: proto.TelemetryProtocol | None = None,
                 router: ChannelRouter | None = None) -> None:
        self.settings = settings
        self.video = video
        self.metadata = metadata
        self.clock = clock
        self.payload_type = payload_type
        self.fov = fov
        self.diagnostics = diagnostics
        self.protocol = telemetry_protocol or _default_protocol()
        self.router = router if router is not None else ChannelRouter()
        self.frames_sent = 0
        self.metadata_sent = 0
        #: Tracking debug recorder (`append((camera_id, seq, capture_ns, fov))`), or None.
        self.trace: Any = None

    def consume(self, sample: Any) -> None:
        meta = sample.meta
        # One rounding, at the boundary, shared by the RTP timestamp and the
        # nanosecond field, so the video and metadata streams can never disagree.
        nanoseconds = sim_time_ns(meta.sim_time_s)
        rtp_timestamp = self.clock.ticks_for_ns(nanoseconds)
        source_format = _source_format_for(sample, self.settings)

        # Convert + packetize + send, entirely inside one GIL-released call.
        self.video.send_frame(sample.data, source_format, rtp_timestamp)
        self.frames_sent += 1

        if self.metadata is not None:
            active_fov_rad = self.fov.get(self.settings.stream)
            record = proto.TelemetryRecord(
                kind=proto.KIND_CAMERA_METADATA,
                stream=self.settings.stream,
                # `meta.seq` is the internal SAMPLE sequence, preserved verbatim
                # (requirement 5). RTP's own packet sequence is independent of it,
                # and a gap here means the bounded queue dropped a frame.
                seq=meta.seq,
                sim_time_ns=nanoseconds,
                rtp_timestamp=rtp_timestamp,
                values=proto.CameraMetadataValues(
                    camera_id=self.settings.camera_id,
                    stream=self.settings.stream,
                    monochrome=source_format != SOURCE_BGRA8_COLOR,
                    width_px=self.settings.width_px,
                    height_px=self.settings.height_px,
                    active_fov_rad=active_fov_rad,
                    ssrc=self.settings.ssrc,
                    payload_type=self.payload_type,
                ),
            )
            self.metadata_sent += _dispatch(
                self.protocol, record, self.metadata, self.router)
            if self.trace is not None:
                self.trace.append((self.settings.camera_id, meta.seq, nanoseconds,
                                   active_fov_rad))

    def close(self) -> None:
        self.video.close()
        if self.metadata is not None:
            self.metadata.close()


class DisabledStreamConsumer(ConsumerBase):
    """Drain a configured queue while deliberately emitting no datagrams."""

    def __init__(self, stream: str) -> None:
        self.stream = stream
        self.consumed = 0

    def consume(self, sample: Any) -> None:
        self.consumed += 1


class TelemetrySender(ConsumerBase):
    """One non-video stream: build the neutral record, encode, send immediately."""

    def __init__(self, stream: str, kind: str, sender: DatagramSender, clock: RtpClock,
                 diagnostics: DiagnosticLog,
                 telemetry_protocol: proto.TelemetryProtocol | None = None,
                 router: ChannelRouter | None = None, wire_stream: str | None = None) -> None:
        self.stream = stream
        #: The stream name records carry (a copied tower's `stream` is "<tower>/<name>").
        self.wire_stream = wire_stream or stream
        self.kind = kind
        self.sender = sender
        self.clock = clock
        self.diagnostics = diagnostics
        self.protocol = telemetry_protocol or _default_protocol()
        self.router = router if router is not None else ChannelRouter()
        self.sent = 0

    def consume(self, sample: Any) -> None:
        meta = sample.meta
        nanoseconds = sim_time_ns(meta.sim_time_s)
        record = proto.TelemetryRecord(
            kind=self.kind, stream=self.wire_stream, seq=meta.seq,
            sim_time_ns=nanoseconds, rtp_timestamp=self.clock.ticks_for_ns(nanoseconds),
            values=self._values(sample),
        )
        self.sent += _dispatch(self.protocol, record, self.sender, self.router)

    def _values(self, sample: Any) -> Any:
        """Internal sample -> published values. The only place the two shapes meet."""
        if self.kind == proto.KIND_IMU:
            return proto.ImuValues(
                roll_pitch_yaw_rad=tuple(sample.roll_pitch_yaw_rad),
                angular_rate_rad_s=tuple(sample.angular_rate_rad_s),
                linear_acceleration_m_s2=tuple(sample.linear_acceleration_m_s2))
        if self.kind == proto.KIND_LRF:
            return proto.LrfValues(range_m=sample.range_m,
                                   in_configured_range=bool(sample.in_configured_range))
        if self.kind == proto.KIND_ENCODER:
            return proto.EncoderValues(pan_rad=sample.pan_rad, tilt_rad=sample.tilt_rad)
        raise ValueError(f"{self.stream}: no published values for record kind {self.kind!r}.")

    def close(self) -> None:
        self.sender.close()


class GimbalStateSender(ConsumerBase):
    'The reported gimbal state (`docs/reference/requirements.md` §5.7).'

    def __init__(self, sender: DatagramSender, clock: RtpClock,
                 diagnostics: DiagnosticLog,
                 telemetry_protocol: proto.TelemetryProtocol | None = None,
                 router: ChannelRouter | None = None) -> None:
        self.sender = sender
        self.clock = clock
        self.diagnostics = diagnostics
        self.protocol = telemetry_protocol or _default_protocol()
        self.router = router if router is not None else ChannelRouter()
        self.sent = 0
        self._seq = 0

    def consume(self, report: Any) -> None:
        nanoseconds = sim_time_ns(report.sim_timestamp)
        self._seq += 1
        record = proto.TelemetryRecord(
            kind=proto.KIND_GIMBAL_STATE, stream=GIMBAL_STATE_STREAM, seq=self._seq,
            sim_time_ns=nanoseconds, rtp_timestamp=self.clock.ticks_for_ns(nanoseconds),
            values=proto.GimbalStateValues(
                pan_position_rad=report.pan_position_rad,
                tilt_position_rad=report.tilt_position_rad,
                pan_rate_cmd_rad_s=report.pan_rate_cmd_rad_s,
                tilt_rate_cmd_rad_s=report.tilt_rate_cmd_rad_s,
                pan_rate_meas_rad_s=report.pan_rate_meas_rad_s,
                tilt_rate_meas_rad_s=report.tilt_rate_meas_rad_s,
                command_age_s=report.command_age_s,
                active_fov_cam1_rad=report.active_fov_cam1_rad,
                active_fov_cam2_rad=report.active_fov_cam2_rad,
                # The control domain owns these strings; mapping them onto wire codes is the
                # protocol's decision, not this adapter's.
                pan_limit_state=_enum_value(report.pan_limit_state),
                tilt_limit_state=_enum_value(report.tilt_limit_state),
                safety_state=_enum_value(report.safety_state),
                last_accepted_seq=report.last_accepted_seq,
                accepted_commands=report.accepted_commands,
                rejected_commands=report.rejected_commands,
            ),
        )
        self.sent += _dispatch(self.protocol, record, self.sender, self.router)

    def close(self) -> None:
        self.sender.close()


@dataclass(frozen=True)
class SensorGeometrySample:
    """One scheduled publication of the configured frame tree.

    `values` is port block 0's tree; `copies` holds each further tower's tree,
    in the order of the sender's copy endpoints.
    """

    sim_timestamp: float
    values: proto.SensorGeometryValues
    copies: tuple[proto.SensorGeometryValues, ...] = ()


class SensorGeometrySender(ConsumerBase):
    """The tower frame tree, repeated at a low rate so late clients receive it.

    `copies` are each further tower's geometry endpoints; each gets that tower's
    tree from the sample (`SensorGeometrySample.copies`) with the same header.
    """

    def __init__(self, sender: DatagramSender, clock: RtpClock,
                 diagnostics: DiagnosticLog,
                 telemetry_protocol: proto.TelemetryProtocol | None = None,
                 router: ChannelRouter | None = None,
                 copies: Sequence[DatagramSender] = ()) -> None:
        self._targets = (sender, *copies)
        self.sender = FanOutSender(self._targets) if copies else sender
        self.clock = clock
        self.diagnostics = diagnostics
        self.protocol = telemetry_protocol or _default_protocol()
        self.router = router if router is not None else ChannelRouter()
        self.sent = 0
        self._seq = 0

    def consume(self, sample: SensorGeometrySample) -> None:
        nanoseconds = sim_time_ns(sample.sim_timestamp)
        self._seq += 1
        trees = (sample.values, *sample.copies)
        if len(trees) != len(self._targets):
            raise ValueError(f"sensor_geometry: {len(trees)} frame trees for {len(self._targets)} port blocks")
        for target, values in zip(self._targets, trees):
            record = proto.TelemetryRecord(
                kind=proto.KIND_SENSOR_GEOMETRY, stream=SENSOR_GEOMETRY_STREAM, seq=self._seq,
                sim_time_ns=nanoseconds, rtp_timestamp=self.clock.ticks_for_ns(nanoseconds),
                values=values)
            self.sent += _dispatch(self.protocol, record, target, self.router)

    def close(self) -> None:
        self.sender.close()


def _enum_value(value: Any) -> str:
    return str(getattr(value, "value", value))


#: Internal stream name -> published record kind, for the non-video streams.
TELEMETRY_RECORD_KINDS: Final = {
    dt.STREAM_PAYLOAD_IMU: proto.KIND_IMU,
    dt.STREAM_VEHICLE_IMU: proto.KIND_IMU,
    dt.STREAM_LRF: proto.KIND_LRF,
    dt.STREAM_PAN_TILT: proto.KIND_ENCODER,
}

GIMBAL_STATE_STREAM: Final = "gimbal_state"
SENSOR_GEOMETRY_STREAM: Final = "sensor_geometry"


@dataclass
class NetworkOutputs:
    """Every outbound stream, opened and ready to register on the pipeline."""

    backend: TransportBackend
    config: NetworkConfig
    fov: ActiveFovRegistry
    video_senders: dict[str, VideoStreamSender]
    telemetry_senders: dict[str, ConsumerBase]
    disabled_consumers: dict[str, ConsumerBase] = field(default_factory=dict)
    protocol: Any = None
    router: ChannelRouter = field(default_factory=ChannelRouter)

    def consumers(self) -> dict[str, ConsumerBase]:
        """Stream name -> consumer, ready for `DataPipeline.register_consumer`."""
        merged: dict[str, ConsumerBase] = dict(self.video_senders)
        merged.update(self.telemetry_senders)
        merged.update(self.disabled_consumers)
        return merged

    def sdp_documents(self) -> dict[str, str]:
        """Per-camera SDP, for an external receiver's `--sdp-in`."""
        return {stream: sender.video.sdp() for stream, sender in self.video_senders.items()}

    def stats_lines(self) -> list[str]:
        lines = []
        for stream, sender in sorted(self.video_senders.items()):
            stats = sender.video.stats()
            lines.append(
                f"  {stream}: frames={stats.frames} packets={stats.packets} "
                f"bytes={stats.bytes} errors={stats.errors} "
                f"rtp_resyncs={stats.timestamp_resyncs} metadata={sender.metadata_sent}"
            )
        for stream, sender in sorted(self.telemetry_senders.items()):
            stats = sender.sender.stats()  # type: ignore[attr-defined]
            lines.append(
                f"  {stream}: datagrams={stats.packets} bytes={stats.bytes} "
                f"errors={stats.errors}"
            )
        return lines

    def close(self) -> None:
        self.backend.close()


def build_network_outputs(backend: TransportBackend, config: NetworkConfig,
                          initial_fov_rad: Mapping[str, float],
                          diagnostics: DiagnosticLog,
                          telemetry_protocol: proto.TelemetryProtocol | None = None,
                          tower_telemetry: Mapping[str, Mapping[str, Endpoint]] | None = None,
                          vehicle_copies: Sequence[Mapping[str, Endpoint]] = (),
                          ) -> NetworkOutputs:
    """Open every outbound stream. Fails loudly if any one of them cannot open.

    `tower_telemetry` maps each copied tower's stream prefix ("<tower>/") to its
    shifted tower endpoints (`NetworkConfig.tower_ports`). Its senders are keyed
    prefix + stream and send the same records as port block 0's on those ports.
    `vehicle_copies` holds each copied tower's endpoints for the copied vehicle
    streams (`TowerPorts.vehicle`), in layout order: vehicle_imu's datagrams also
    go there, and each gets its tower's sensor_geometry tree.
    """
    if telemetry_protocol is None:
        telemetry_protocol = proto.load_telemetry_protocol(config.protocol)
    fov = ActiveFovRegistry(initial_fov_rad)
    video_senders: dict[str, VideoStreamSender] = {}
    telemetry_senders: dict[str, ConsumerBase] = {}
    disabled_consumers: dict[str, ConsumerBase] = {}
    router = ChannelRouter()
    description = proto.describe(telemetry_protocol)

    # Extra channels first, so a protocol that addresses one on its very first
    # record finds it open. An undeclared channel is a startup failure with a
    # named key, not a runtime send error thirty seconds in.
    for channel in proto.extra_channels(telemetry_protocol):
        if channel not in config.telemetry:
            raise ValueError(
                f"protocol {config.protocol!r} declares extra channel {channel!r}, "
                f"which has no endpoint under network.outbound.telemetry.vehicle in "
                f"config/network.yaml. Configured: {', '.join(sorted(config.telemetry))}."
            )
        endpoint = config.telemetry[channel]
        if channel not in config.telemetry_enabled:
            raise ValueError(
                f"protocol {config.protocol!r} declares extra channel {channel!r}, "
                f"but {telemetry_where(channel)}.enabled is false."
            )
        router.add(channel, backend.open_datagram_sender(endpoint.host, endpoint.port))
        diagnostics.record(0.0, channel, EVENT_STREAM_OPENED,
                           f"{description} to {endpoint} (protocol-declared channel)")

    for stream, settings in config.video.items():
        video = backend.open_video_sender(VideoStreamConfig(
            host=settings.endpoint.host, port=settings.endpoint.port,
            width_px=settings.width_px, height_px=settings.height_px,
            fps_numerator=settings.fps_numerator, fps_denominator=settings.fps_denominator,
            rtp_clock_rate_hz=config.clock.clock_rate_hz, payload_type=config.payload_type,
            ssrc=settings.ssrc, path_mtu_bytes=config.path_mtu_bytes,
            send_buffer_bytes=config.send_buffer_bytes,
        ))
        metadata = (backend.open_datagram_sender(
            settings.metadata_endpoint.host, settings.metadata_endpoint.port)
            if settings.metadata_enabled else None)
        video_senders[stream] = VideoStreamSender(
            settings, video, metadata, config.clock, config.payload_type, fov, diagnostics,
            telemetry_protocol, router)
        metadata_text = (f"metadata to {settings.metadata_endpoint}"
                         if settings.metadata_enabled else "metadata disabled by configuration")
        diagnostics.record(0.0, stream, EVENT_STREAM_OPENED,
                           f"RFC 4175 to {settings.endpoint}, {metadata_text}, "
                           f"ssrc 0x{settings.ssrc:08X}")

    def open_stream(stream: str) -> list[DatagramSender]:
        """The stream's sender, then one per further tower's copy endpoint."""
        endpoint = config.telemetry[stream]
        copies = [ports[stream] for ports in vehicle_copies if stream in ports]
        senders = [backend.open_datagram_sender(where.host, where.port) for where in (endpoint, *copies)]
        shown = ", ".join(str(where) for where in (endpoint, *copies))
        diagnostics.record(0.0, stream, EVENT_STREAM_OPENED, f"{description} to {shown}")
        return senders

    for stream, kind in TELEMETRY_RECORD_KINDS.items():
        if stream not in config.telemetry_enabled:
            disabled_consumers[stream] = DisabledStreamConsumer(stream)
            continue
        opened = open_stream(stream)
        sender = FanOutSender(opened) if len(opened) > 1 else opened[0]
        telemetry_senders[stream] = TelemetrySender(
            stream, kind, sender, config.clock, diagnostics, telemetry_protocol, router)
        router.add(stream, sender)

    if GIMBAL_STATE_STREAM in config.telemetry_enabled:
        endpoint = config.telemetry[GIMBAL_STATE_STREAM]
        sender = backend.open_datagram_sender(endpoint.host, endpoint.port)
        telemetry_senders[GIMBAL_STATE_STREAM] = GimbalStateSender(
            sender, config.clock, diagnostics, telemetry_protocol, router)
        router.add(GIMBAL_STATE_STREAM, sender)
        diagnostics.record(0.0, GIMBAL_STATE_STREAM, EVENT_STREAM_OPENED,
                           f"{description} to {endpoint}")
    else:
        disabled_consumers[GIMBAL_STATE_STREAM] = DisabledStreamConsumer(
            GIMBAL_STATE_STREAM)

    if SENSOR_GEOMETRY_STREAM in config.telemetry_enabled:
        first, *copies = open_stream(SENSOR_GEOMETRY_STREAM)
        telemetry_senders[SENSOR_GEOMETRY_STREAM] = SensorGeometrySender(
            first, config.clock, diagnostics, telemetry_protocol, router, copies)
        router.add(SENSOR_GEOMETRY_STREAM, first)
    else:
        disabled_consumers[SENSOR_GEOMETRY_STREAM] = DisabledStreamConsumer(
            SENSOR_GEOMETRY_STREAM)

    for prefix, endpoints in (tower_telemetry or {}).items():
        for stream, endpoint in endpoints.items():
            key = prefix + stream
            if stream not in config.telemetry_enabled:
                disabled_consumers[key] = DisabledStreamConsumer(key)
                continue
            sender = backend.open_datagram_sender(endpoint.host, endpoint.port)
            telemetry_senders[key] = (
                GimbalStateSender(sender, config.clock, diagnostics, telemetry_protocol, router)
                if stream == GIMBAL_STATE_STREAM else
                TelemetrySender(key, TELEMETRY_RECORD_KINDS[stream], sender, config.clock, diagnostics,
                                telemetry_protocol, router, wire_stream=stream))
            router.add(key, sender)
            diagnostics.record(0.0, key, EVENT_STREAM_OPENED, f"{description} to {endpoint}")

    return NetworkOutputs(
        backend=backend, config=config, fov=fov,
        video_senders=video_senders, telemetry_senders=telemetry_senders,
        disabled_consumers=disabled_consumers,
        protocol=telemetry_protocol, router=router,
    )
