"""A worked second protocol, deliberately unlike EOT1 in every choice it makes.

This exists for the same reason the `pure_python` transport backend does: a seam
is only real if something other than the default goes through it. Nothing in the
project speaks this protocol, and nothing depends on it. Copy it as the starting
point for your own and change whatever you like.

Every difference from EOT1 below is a difference a real device protocol tends to
have, and each is here to show how it is handled:

===========================  =========================  =========================
Concern                      EOT1                       here
===========================  =========================  =========================
Byte order                   big-endian                 little-endian
Header                       32 bytes, magic + version  6 bytes, one sync byte
Integrity                    CRC32                      8-bit sum
Angles                       radians                    degrees
Numbers                      float64                    float32
Sequence                     64-bit, never wraps        16-bit, wraps
Absent optional value        explicit presence bitmask  substituted, flagged
Timestamp                    nanoseconds, on every one  none at all
Camera metadata              transmitted                not transmitted
===========================  =========================  =========================

Two of those deserve comment, because they are choices with consequences rather
than arbitrary variation.

**No timestamp.** Many device protocols carry only a counter, and this one shows
that such a format is expressible. The cost is real and falls on the consumer:
`docs/reference/protocols.md` §1 measures how wrong arrival-time-derived rates can
be, and a consumer of this protocol has no way to recover the true sample time.
If your format has room for a timestamp, carry `record.sim_time_ns`.

**A wrapping 16-bit counter.** `record.seq` is 64-bit and does not wrap;
truncating it to 16 bits is legal and common, and it means a consumer must unwrap
modulo 2**16 and can no longer distinguish a 65536-sample gap from none.
"""

from __future__ import annotations

import math
import struct
from typing import Final, Iterable

from ..protocol import (
    KIND_ENCODER,
    KIND_GIMBAL_STATE,
    KIND_IMU,
    KIND_LRF,
    COMMAND_CENTER,
    COMMAND_FOV,
    COMMAND_MOVE,
    COMMAND_STOP,
    CommandProtocolBase,
    CommandRequest,
    Datagram,
    ProtocolError,
    TelemetryProtocolBase,
    TelemetryRecord,
)

SYNC_BYTE: Final = 0xA5

MSG_ENCODER: Final = 0x10
MSG_PAYLOAD_IMU: Final = 0x11
MSG_VEHICLE_IMU: Final = 0x12
MSG_LRF: Final = 0x13
MSG_GIMBAL_STATE: Final = 0x14
MSG_COMMAND: Final = 0x20

#: `<` is little-endian, packed: sync, message id, payload length, counter, flags.
#: Payload length excludes this header and the trailing checksum byte, so a whole
#: message is 6 + length + 1 bytes.
_HEADER: Final = struct.Struct("<BBBHB")
HEADER_BYTES: Final = 6

#: Flag bits in the header's status byte. Their meaning is per-message.
FLAG_VALID: Final = 1 << 0          # LRF: the return was in configured range
FLAG_RATE_MEASURED: Final = 1 << 1  # gimbal state: measured rates are real values
FLAG_AGE_KNOWN: Final = 1 << 2      # gimbal state: command age is a real value

_ENCODER: Final = struct.Struct("<2f")
_IMU: Final = struct.Struct("<9f")
_LRF: Final = struct.Struct("<f")
_GIMBAL: Final = struct.Struct("<6fBB")

_IMU_MESSAGE_IDS: Final = {"payload_imu": MSG_PAYLOAD_IMU, "vehicle_imu": MSG_VEHICLE_IMU}

_SAFETY_CODES: Final = {
    "startup_zero": 0, "active": 1, "timeout_decay": 2, "timed_out": 3,
    "stopped": 4, "centering": 5,
}
_LIMIT_CODES: Final = {
    "ok": 0, "approach_min": 1, "at_min": 2, "approach_max": 3, "at_max": 4,
}
_UNKNOWN_CODE: Final = 255

_COMMAND_OPCODES: Final = {0: COMMAND_MOVE, 1: COMMAND_STOP, 2: COMMAND_CENTER, 3: COMMAND_FOV}
_COMMAND_CODES: Final = {name: code for code, name in _COMMAND_OPCODES.items()}


def _deg(radians: float) -> float:
    return math.degrees(radians)


def frame(message_id: int, counter: int, flags: int, payload: bytes) -> bytes:
    """Wrap one payload in the header and trailing checksum."""
    if len(payload) > 0xFF:
        raise ValueError(
            f"message 0x{message_id:02X} payload is {len(payload)} bytes; this "
            f"protocol's length field is one byte and cannot exceed 255.")
    message = bytearray(_HEADER.pack(SYNC_BYTE, message_id, len(payload),
                                     counter & 0xFFFF, flags & 0xFF))
    message += payload
    message.append(sum(message) & 0xFF)
    return bytes(message)


def unframe(datagram: bytes) -> tuple[int, int, int, bytes]:
    """Validate and split one message. Raises `ProtocolError` with a counted reason."""
    if len(datagram) < HEADER_BYTES + 1:
        raise ProtocolError(
            "short_datagram",
            f"{len(datagram)} bytes cannot hold a {HEADER_BYTES}-byte header and a checksum.")
    sync, message_id, length, counter, flags = _HEADER.unpack_from(datagram)
    if sync != SYNC_BYTE:
        raise ProtocolError("bad_sync", f"expected 0x{SYNC_BYTE:02X}, got 0x{sync:02X}.")
    expected = HEADER_BYTES + length + 1
    if len(datagram) != expected:
        raise ProtocolError(
            "length_mismatch",
            f"header declares {length} payload bytes ({expected} total) but the "
            f"datagram is {len(datagram)} bytes.")
    checksum = sum(datagram[:-1]) & 0xFF
    if checksum != datagram[-1]:
        raise ProtocolError(
            "bad_checksum",
            f"declared 0x{datagram[-1]:02X}, computed 0x{checksum:02X}.")
    return message_id, counter, flags, datagram[HEADER_BYTES:-1]


class CompactTelemetryProtocol(TelemetryProtocolBase):
    """Little-endian float32 telemetry in degrees, one message per record."""

    def describe(self) -> str:
        return "example_compact: little-endian, float32, degrees, 8-bit sum checksum"

    def encode(self, record: TelemetryRecord) -> Iterable[Datagram]:
        values = record.values
        if record.kind == KIND_ENCODER:
            payload = _ENCODER.pack(_deg(values.pan_rad), _deg(values.tilt_rad))
            return (Datagram(frame(MSG_ENCODER, record.seq, 0, payload)),)

        if record.kind == KIND_IMU:
            message_id = _IMU_MESSAGE_IDS.get(record.stream)
            if message_id is None:
                raise ValueError(
                    f"no message id for IMU stream {record.stream!r}; known: "
                    f"{', '.join(sorted(_IMU_MESSAGE_IDS))}.")
            payload = _IMU.pack(
                *(_deg(v) for v in values.roll_pitch_yaw_rad),
                *(_deg(v) for v in values.angular_rate_rad_s),
                *values.linear_acceleration_m_s2)
            return (Datagram(frame(message_id, record.seq, 0, payload)),)

        if record.kind == KIND_LRF:
            # Range is transmitted whether or not it was in range; the flag says
            # which, so a consumer is never left guessing why a value looks odd.
            flags = FLAG_VALID if values.in_configured_range else 0
            return (Datagram(frame(MSG_LRF, record.seq, flags,
                                   _LRF.pack(values.range_m))),)

        if record.kind == KIND_GIMBAL_STATE:
            # This format has no way to say "absent", so absence is substituted
            # with zero AND flagged. Silently substituting without the flag is
            # the bug this shows how to avoid: a consumer cannot tell a real zero
            # rate from a rate the controller could not compute.
            measured = (values.pan_rate_meas_rad_s is not None
                        and values.tilt_rate_meas_rad_s is not None)
            flags = (FLAG_RATE_MEASURED if measured else 0)
            if values.command_age_s is not None:
                flags |= FLAG_AGE_KNOWN
            payload = _GIMBAL.pack(
                _deg(values.pan_position_rad), _deg(values.tilt_position_rad),
                _deg(values.pan_rate_cmd_rad_s), _deg(values.tilt_rate_cmd_rad_s),
                _deg(values.pan_rate_meas_rad_s or 0.0),
                _deg(values.tilt_rate_meas_rad_s or 0.0),
                _SAFETY_CODES.get(values.safety_state, _UNKNOWN_CODE),
                _LIMIT_CODES.get(values.pan_limit_state, _UNKNOWN_CODE))
            return (Datagram(frame(MSG_GIMBAL_STATE, record.seq, flags, payload)),)

        # Camera metadata and sensor geometry: this protocol has no message for
        # them. Returning nothing is the clean way to opt out of a record kind.
        return ()

    def decode(self, datagram: bytes, channel: str) -> TelemetryRecord | None:
        # Without this override the inherited EOT1 decode would read these bytes
        # as a malformed EOT1 message; say what is actually going on instead.
        raise ProtocolError(
            "encode_only",
            "example_compact is a lossy encode-only demonstration; it has no client decode.")


class CompactCommandProtocol(CommandProtocolBase):
    """The inbound half: one little-endian command message."""

    #: opcode, camera id, pan rate deg/s, tilt rate deg/s, FOV degrees.
    _COMMAND: Final = struct.Struct("<BB3f")

    def describe(self) -> str:
        return "example_compact commands: little-endian, float32, degrees"

    def decode(self, datagram: bytes) -> CommandRequest | None:
        message_id, counter, _flags, payload = unframe(datagram)
        if message_id != MSG_COMMAND:
            # Not an error: a device that multiplexes other traffic onto this
            # port is entitled to, and ignoring it silently is correct.
            return None
        if len(payload) != self._COMMAND.size:
            raise ProtocolError(
                "bad_payload_length",
                f"command payload is {len(payload)} bytes, expected {self._COMMAND.size}.")
        opcode, camera_id, pan_dps, tilt_dps, fov_deg = self._COMMAND.unpack(payload)
        kind = _COMMAND_OPCODES.get(opcode)
        if kind is None:
            raise ProtocolError("unknown_command_kind", f"opcode {opcode} is not defined.")
        return CommandRequest(
            kind=kind, seq=counter,
            pan_rate_rad_s=math.radians(pan_dps),
            tilt_rate_rad_s=math.radians(tilt_dps),
            camera_id=camera_id,
            fov_rad=math.radians(fov_deg),
        )


def encode_command(kind: str, counter: int, *, pan_rate_rad_s: float = 0.0,
                   tilt_rate_rad_s: float = 0.0, camera_id: int = 0,
                   fov_rad: float = 0.0) -> bytes:
    """Build one command message. For tests and for anyone driving this example."""
    payload = CompactCommandProtocol._COMMAND.pack(
        _COMMAND_CODES[kind], camera_id, _deg(pan_rate_rad_s), _deg(tilt_rate_rad_s),
        _deg(fov_rad))
    return frame(MSG_COMMAND, counter, 0, payload)
