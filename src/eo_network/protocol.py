'The output/input protocol seam: what the simulator publishes, and what it needs back.'

from __future__ import annotations

import importlib
from dataclasses import dataclass
from typing import Any, Final, Iterable, Protocol, runtime_checkable

# ---------------------------------------------------------------------------
# Record kinds
# ---------------------------------------------------------------------------
# A KIND identifies the shape of `TelemetryRecord.values`; a STREAM identifies
# which device produced it. They differ for the two IMUs, which share a kind and
# have distinct streams, so a protocol can handle both with one branch and still
# tell them apart.

KIND_IMU: Final = "imu"
KIND_ENCODER: Final = "encoder"
KIND_LRF: Final = "lrf"
KIND_GIMBAL_STATE: Final = "gimbal_state"
KIND_CAMERA_METADATA: Final = "camera_metadata"
KIND_SENSOR_GEOMETRY: Final = "sensor_geometry"
#: Debug only: simulator truth for the oracle tracker. Published by the scene
#: Supervisor (never by the tower) and only in `run_example.py --truth-stream` runs.
KIND_SCENE_TRUTH: Final = "scene_truth"

KINDS: Final = (KIND_IMU, KIND_ENCODER, KIND_LRF, KIND_GIMBAL_STATE, KIND_CAMERA_METADATA,
                KIND_SENSOR_GEOMETRY, KIND_SCENE_TRUTH)


# ---------------------------------------------------------------------------
# Values published on each stream. Units are in the field names and are SI.
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class ImuValues:
    """One payload-IMU or vehicle-IMU sample.

    `roll_pitch_yaw_rad` is absolute orientation from the InertialUnit;
    `angular_rate_rad_s` is the rate gyro; `linear_acceleration_m_s2` includes
    gravity, as the Webots Accelerometer reports it. Axes are the device frame
    documented in `docs/reference/frames-and-units.md`; a protocol that needs a different axis or
    sign convention performs that mapping itself.
    """

    roll_pitch_yaw_rad: tuple[float, float, float]
    angular_rate_rad_s: tuple[float, float, float]
    linear_acceleration_m_s2: tuple[float, float, float]


@dataclass(frozen=True)
class EncoderValues:
    """Pan and tilt joint feedback, radians, measured from the configured zeros.

    Pan zero is along vehicle forward and tilt zero is horizontal
    (`docs/reference/frames-and-units.md`); positive senses are the joint axis senses recorded there.
    """

    pan_rad: float
    tilt_rad: float


@dataclass(frozen=True)
class LrfValues:
    """One laser-rangefinder sample.

    `in_configured_range` is the device-level observation that the return fell
    inside the configured minimum and maximum; `range_m` is reported regardless
    so a protocol can decide for itself what to transmit when it is False.
    """

    range_m: float
    in_configured_range: bool


@dataclass(frozen=True)
class GimbalStateValues:
    """The reported gimbal state (`docs/reference/protocols.md`).

    The three optional fields are `None` when the controller could not compute
    them, which is distinct from a computed zero. A protocol with no way to
    express absence must choose a substitute deliberately rather than letting a
    `None` reach `struct.pack`.

    `pan_limit_state` and `tilt_limit_state` are one of `ok`, `approach_min`,
    `at_min`, `approach_max`, `at_max`. `safety_state` is one of `startup_zero`,
    `active`, `timeout_decay`, `timed_out`, `stopped`, `centering`.
    """

    pan_position_rad: float
    tilt_position_rad: float
    pan_rate_cmd_rad_s: float
    tilt_rate_cmd_rad_s: float
    pan_rate_meas_rad_s: float | None
    tilt_rate_meas_rad_s: float | None
    command_age_s: float | None
    active_fov_cam1_rad: float
    active_fov_cam2_rad: float
    active_fov_cam3_rad: float
    pan_limit_state: str
    tilt_limit_state: str
    safety_state: str
    last_accepted_seq: int | None
    accepted_commands: int
    rejected_commands: int


@dataclass(frozen=True)
class CameraMetadataValues:
    """Describes one video frame. The frame itself is not part of this seam.

    Video is RFC 4175 / RTP and is deliberately outside a protocol's reach: it is
    a published standard and an external receiver already knows how to decode it.
    This record is the sidecar that names the frame's geometry and live FOV, and
    `rtp_timestamp` on the record is the join key to the video stream carrying
    the identical value. A protocol that has no use for it returns no datagrams.
    """

    camera_id: int
    stream: str
    monochrome: bool
    width_px: int
    height_px: int
    active_fov_rad: float
    ssrc: int
    payload_type: int


@dataclass(frozen=True)
class GeometryFrameValues:
    """One rigid frame of the tower, relative to its parent frame.

    The child's pose in the parent is `translation_m` then `rotation_xyzw` (a unit
    quaternion, x/y/z/w). `joint_axis` is None for a fixed mount; for a revolute
    joint it is the unit axis, in the frame's own axes, about which the joint
    angle of the same name (`pan`, `tilt` on the pan/tilt stream) is applied
    after the static transform. Frame names and axes follow `docs/reference/frames-and-units.md`.
    """

    name: str
    parent: str
    translation_m: tuple[float, float, float]
    rotation_xyzw: tuple[float, float, float, float]
    joint_axis: tuple[float, float, float] | None = None


@dataclass(frozen=True)
class SensorGeometryValues:
    """The tower's frame tree, published so clients never hard-code mounts.

    `version` changes whenever any frame changes, so a client can detect a new
    structure without comparing every number. Parents precede children.
    """

    version: int
    frames: tuple[GeometryFrameValues, ...]


#: Target classes on the scene_truth stream (as in truth_targets.json).
SCENE_TARGET_CLASSES: Final = ("fleet", "traffic", "pedestrian")


@dataclass(frozen=True)
class WorldPoseValues:
    """A world pose: `translation_m`, then the x/y/z/w unit quaternion (world from body)."""

    translation_m: tuple[float, float, float]
    rotation_xyzw: tuple[float, float, float, float]


@dataclass(frozen=True)
class SceneTargetValues:
    """One truth target at one simulation step (scene_truth stream).

    `position_m` is the target frame's origin in the world. Its attitude is
    `R = Rz(yaw) Ry(pitch) Rx(bank)` (cars and pedestrians are level: pitch and
    bank are zero). `velocity_m_s` is the scenario model's analytic velocity for
    fleet targets and None for cars and pedestrians, whose poses are read back
    from Webots. `box_centre_m` and `box_half_size_m` are the target's
    collision-shape box in its own frame (as in truth_targets.json), or None when
    the scene could not size it.
    """

    target_id: str
    target_class: str
    position_m: tuple[float, float, float]
    yaw_pitch_bank_rad: tuple[float, float, float]
    velocity_m_s: tuple[float, float, float] | None
    box_centre_m: tuple[float, float, float] | None
    box_half_size_m: tuple[float, float, float] | None


@dataclass(frozen=True)
class SceneTruthValues:
    """Debug only: the scene's truth row for one simulation step.

    Never consumed by the tower; its only consumer is the oracle tracker. The
    values are the ground_truth.csv row of the same step, so the truth timing rule
    applies unchanged (docs/reference/tracking-debug.md#truth-timing-rule): a frame
    captured at step k shows fleet targets as in row k-1, and the vehicle and
    sensor head (and cars and pedestrians) as in row k.

    An encoder may split one record into several datagrams; each then carries the
    same poses, a contiguous slice of `targets`, and `part_index` of `part_count`.
    """

    vehicle: WorldPoseValues | None
    sensor_head: WorldPoseValues | None
    targets: tuple[SceneTargetValues, ...]
    part_index: int = 0
    part_count: int = 1


@dataclass(frozen=True)
class TelemetryRecord:
    """One published sample, ready to be encoded.

    `sim_time_ns` is integer nanoseconds of Webots simulation time and is the
    authoritative clock for every sample in this project
    (`docs/reference/protocols.md` §1). A protocol whose format has no timestamp
    field is legal — real hardware protocols frequently have none — but be aware
    that its consumers then have only `seq` to detect loss, and nothing at all
    with which to recover true sample timing. `rtp_timestamp` is the same instant
    on the 90 kHz RTP clock, provided for joining camera metadata to video.
    """

    kind: str
    stream: str
    seq: int
    sim_time_ns: int
    rtp_timestamp: int
    values: Any


@dataclass(frozen=True)
class Datagram:
    """One encoded message and the configured channel it leaves by.

    `channel` names an entry under `network.outbound.telemetry` in
    `config/network.yaml`. It defaults to the record's own stream, so a protocol
    that keeps the standard one-stream-one-port layout never sets it. A protocol
    that wants its own port names a channel here and declares it from
    `extra_channels()` so the endpoint is opened and validated at startup.
    """

    payload: bytes
    channel: str | None = None


# ---------------------------------------------------------------------------
# Inbound: the complete set of things the gimbal can be told to do
# ---------------------------------------------------------------------------

COMMAND_MOVE: Final = "move"
COMMAND_STOP: Final = "stop"
COMMAND_CENTER: Final = "center"
COMMAND_FOV: Final = "fov"

COMMAND_KINDS: Final = (COMMAND_MOVE, COMMAND_STOP, COMMAND_CENTER, COMMAND_FOV)


@dataclass(frozen=True)
class CommandRequest:
    """What the simulator needs from one inbound command datagram.

    This is the whole requirement. However your tracker frames a command on the
    wire, decoding it into one of these is sufficient and nothing else is read.

    - `kind` — one of `COMMAND_KINDS`.
    - `seq` — your sender's sequence number, honoured verbatim. The safety layer
      refuses an out-of-order or replayed value with a counted `STALE_SEQ`; do
      not renumber or repair it here.
    - `pan_rate_rad_s`, `tilt_rate_rad_s` — commanded rates, read only for
      `move`. Velocity commands are the primary interface
      (`docs/reference/requirements.md`).
    - `camera_id`, `fov_rad` — read only for `fov`.

    Out-of-range values are legal to return: the safety layer refuses them with a
    specific reason and counts them. Decode structure here; leave judgement to it.

    The command's *timestamp* is deliberately not a field. The controller stamps
    every command with its own reception time in simulation time, so a sender
    with a wrong clock cannot inject a command that appears fresher than it is
    (`docs/reference/requirements.md`).
    """

    kind: str
    seq: int
    pan_rate_rad_s: float = 0.0
    tilt_rate_rad_s: float = 0.0
    camera_id: int = 0
    fov_rad: float = 0.0

    def __post_init__(self) -> None:
        if self.kind not in COMMAND_KINDS:
            raise ValueError(
                f"CommandRequest.kind must be one of {', '.join(COMMAND_KINDS)}; "
                f"got {self.kind!r}."
            )


class ProtocolError(ValueError):
    """A datagram this protocol refuses, with a slug the receiver counts by.

    Raise this from `decode` for anything malformed: bad magic, wrong length,
    failed checksum, an opcode you do not define. `reason` is a short stable slug
    used as a counter key, so keep the set small and fixed; `detail` is free text
    for the diagnostic log.
    """

    def __init__(self, reason: str, detail: str) -> None:
        super().__init__(f"{reason}: {detail}")
        self.reason = reason
        self.detail = detail


# ---------------------------------------------------------------------------
# The two interfaces
# ---------------------------------------------------------------------------

@runtime_checkable
class TelemetryProtocol(Protocol):
    """Turns published values into bytes. Implement `encode`; the rest is optional."""

    def encode(self, record: TelemetryRecord) -> Iterable[Datagram]:
        """Encode one record as zero or more datagrams.

        Returning an empty sequence is normal and means "this protocol does not
        transmit this record", which is how a format with no LRF message, or no
        camera metadata, opts out cleanly.
        """
        ...

    def decode(self, datagram: bytes, channel: str) -> TelemetryRecord | None:  # pragma: no cover - optional
        """Client side: turn one datagram received on `channel` back into a record.

        Optional for the simulator, which only encodes; a client that selects the
        same protocol uses it so both peers share one layout. Return None to
        ignore a datagram; raise `ProtocolError` for a malformed one.
        """
        ...

    def extra_channels(self) -> Iterable[str]:  # pragma: no cover - optional
        """Channel names beyond the standard streams, opened at startup."""
        ...

    def describe(self) -> str:  # pragma: no cover - optional
        """One line for the run log and diagnostics."""
        ...


@runtime_checkable
class CommandProtocol(Protocol):
    """Turns an inbound datagram into a `CommandRequest`. Implement `decode`."""

    def decode(self, datagram: bytes) -> CommandRequest | None:
        """Decode one datagram.

        Return a `CommandRequest`, or `None` to ignore the datagram silently
        (a keepalive, a heartbeat, a message for someone else). Raise
        `ProtocolError` for anything malformed, which is counted by reason and
        recorded. Never return a command you know to be structurally invalid.
        """
        ...

    def describe(self) -> str:  # pragma: no cover - optional
        """One line for the run log and diagnostics."""
        ...


#: One shared, stateless EOT1 encoder for the base class to delegate to. Created
#: on first use so importing this module stays free of its dependencies.
_DEFAULT_TELEMETRY: Any = None


def default_telemetry_protocol() -> Any:
    """The project's EOT1 encoder, for delegating records you do not handle."""
    global _DEFAULT_TELEMETRY
    if _DEFAULT_TELEMETRY is None:
        from .protocols.eot1 import Eot1TelemetryProtocol
        _DEFAULT_TELEMETRY = Eot1TelemetryProtocol()
    return _DEFAULT_TELEMETRY


class TelemetryProtocolBase:
    """Optional convenience base: the optional half of the interface, plus EOT1.

    Subclass this and override `encode` for the records you care about. There is
    no automatic fallback — a protocol that returns nothing for a record sends
    nothing for it — so a partial protocol has to say which it means:

        class LrfOnly(TelemetryProtocolBase):
            def encode(self, record):
                if record.kind == KIND_LRF:
                    return (Datagram(my_lrf_bytes(record)),)
                return super().encode(record)     # EOT1 for everything else

    Returning `()` instead is the other choice, and means "transmit nothing on
    that stream". Both are legitimate; neither is guessed for you, because a
    stream that silently stopped and a stream that was deliberately switched off
    look identical from the outside.
    """

    def encode(self, record: TelemetryRecord) -> Iterable[Datagram]:
        """EOT1, so `super().encode(record)` keeps the project default."""
        return default_telemetry_protocol().encode(record)

    def decode(self, datagram: bytes, channel: str) -> TelemetryRecord | None:
        """EOT1, so `super().decode(...)` keeps the default for unchanged channels.

        A protocol that changes a record's bytes in `encode` must change them
        here too, or its clients will read the wrong layout.
        """
        return default_telemetry_protocol().decode(datagram, channel)

    def extra_channels(self) -> Iterable[str]:
        return ()

    def describe(self) -> str:
        return type(self).__name__


class CommandProtocolBase:
    """Optional convenience base: supplies the optional half of the interface."""

    def describe(self) -> str:
        return type(self).__name__


# ---------------------------------------------------------------------------
# Selection
# ---------------------------------------------------------------------------
#: Protocols shipped with the project, by the name used in `config/network.yaml`.
#: A name maps to "module:attribute" relative to this package, resolved lazily so
#: that importing this module costs nothing and a broken optional protocol cannot
#: break startup for a run that does not select it.
BUILTIN_TELEMETRY_PROTOCOLS: Final = {
    "eot1": "eo_network.protocols.eot1:Eot1TelemetryProtocol",
    "example_compact": "eo_network.protocols.example_compact:CompactTelemetryProtocol",
}

BUILTIN_COMMAND_PROTOCOLS: Final = {
    "eot1": "eo_network.protocols.eot1:Eot1CommandProtocol",
    "example_compact": "eo_network.protocols.example_compact:CompactCommandProtocol",
}


class ProtocolLoadError(ValueError):
    """A protocol named in configuration could not be loaded."""


def _load(spec: str, builtins: dict[str, str], role: str, key: str) -> Any:
    target = builtins.get(spec, spec)
    if ":" not in target:
        raise ProtocolLoadError(
            f"{key}: {spec!r} is not a built-in {role} protocol and is not a "
            f"'module:ClassName' path. Built-ins: {', '.join(sorted(builtins))}. "
            f"To use your own, give an importable path such as "
            f"'mypackage.myprotocol:MyProtocol' and make sure it is on PYTHONPATH."
        )
    module_name, _, attribute = target.partition(":")
    try:
        module = importlib.import_module(module_name)
    except ImportError as error:
        raise ProtocolLoadError(
            f"{key}: cannot import module {module_name!r} for {role} protocol "
            f"{spec!r}: {error}. Check the module name and that its directory is "
            f"on PYTHONPATH."
        ) from error
    try:
        factory = getattr(module, attribute)
    except AttributeError:
        available = ", ".join(sorted(n for n in vars(module) if not n.startswith("_")))
        raise ProtocolLoadError(
            f"{key}: module {module_name!r} has no attribute {attribute!r}. "
            f"Available: {available or '(none)'}."
        ) from None
    try:
        instance = factory()
    except TypeError as error:
        raise ProtocolLoadError(
            f"{key}: {target!r} could not be constructed with no arguments: {error}. "
            f"A protocol must be instantiable as {attribute}()."
        ) from error
    return instance


def load_telemetry_protocol(spec: str, key: str = "network.protocol") -> TelemetryProtocol:
    """Instantiate the outbound protocol named in configuration."""
    instance = _load(spec, BUILTIN_TELEMETRY_PROTOCOLS, "telemetry", key)
    if not callable(getattr(instance, "encode", None)):
        raise ProtocolLoadError(
            f"{key}: {spec!r} produced {type(instance).__name__}, which has no "
            f"callable 'encode'. A telemetry protocol must implement "
            f"encode(record) -> Iterable[Datagram]."
        )
    return instance


def load_command_protocol(spec: str, key: str = "network.command_protocol") -> CommandProtocol:
    """Instantiate the inbound protocol named in configuration."""
    instance = _load(spec, BUILTIN_COMMAND_PROTOCOLS, "command", key)
    if not callable(getattr(instance, "decode", None)):
        raise ProtocolLoadError(
            f"{key}: {spec!r} produced {type(instance).__name__}, which has no "
            f"callable 'decode'. A command protocol must implement "
            f"decode(datagram) -> CommandRequest | None."
        )
    return instance


def telemetry_decoder(protocol: Any, spec: str, key: str = "network.protocol"):
    """The client-side `decode` of a telemetry protocol, or a clear refusal.

    Clients use the protocol the simulator was configured with; there is no
    silent EOT1 fallback, because that would read another layout as garbage.
    """
    decoder = getattr(protocol, "decode", None)
    if not callable(decoder):
        raise ProtocolLoadError(
            f"{key}: {spec!r} ({type(protocol).__name__}) has no decode(datagram, channel), "
            f"so a client cannot read its telemetry. Add decode to the protocol, or "
            f"subclass TelemetryProtocolBase to keep EOT1 for unchanged channels.")
    return decoder


def describe(protocol: Any) -> str:
    """A one-line description, whether or not the protocol implements `describe`."""
    describer = getattr(protocol, "describe", None)
    if callable(describer):
        return str(describer())
    return type(protocol).__name__


def extra_channels(protocol: Any) -> tuple[str, ...]:
    """Extra channels a protocol declares, or none if it declares none."""
    declared = getattr(protocol, "extra_channels", None)
    if not callable(declared):
        return ()
    return tuple(declared())
