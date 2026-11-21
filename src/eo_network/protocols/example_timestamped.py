"""Worked custom LRF and rate-command layouts; defaults remain EOT1/EOM2/OP1."""
from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Iterable

from ..protocol import (
    COMMAND_MOVE, KIND_LRF, CommandProtocolBase, CommandRequest, Datagram,
    LrfValues, ProtocolError, TelemetryProtocolBase, TelemetryRecord,
)

VERSION = 1
LRF_LAYOUT = struct.Struct("<4sBQQdB")
RATE_LAYOUT = struct.Struct("<4sBQdd")


def _unpack(layout: struct.Struct, magic: bytes, data: bytes) -> tuple:
    if len(data) != layout.size:
        raise ProtocolError("bad_length", f"expected exactly {layout.size} bytes, got {len(data)}")
    fields = layout.unpack(data)
    if fields[0] != magic:
        raise ProtocolError("bad_magic", f"expected {magic!r}")
    if fields[1] != VERSION:
        raise ProtocolError("bad_version", f"expected version {VERSION}, got {fields[1]}")
    return fields


@dataclass(frozen=True)
class LrfPacket:
    seq: int
    sim_time_ns: int
    range_m: float
    in_configured_range: bool


def encode_lrf(packet: LrfPacket) -> bytes:
    return LRF_LAYOUT.pack(b"ELRF", VERSION, packet.seq, packet.sim_time_ns,
                           packet.range_m, packet.in_configured_range)


def decode_lrf(data: bytes) -> LrfPacket:
    _, _, seq, sim_time_ns, range_m, valid = _unpack(LRF_LAYOUT, b"ELRF", data)
    if valid not in (0, 1):
        raise ProtocolError("bad_flag", "LRF validity must be 0 or 1")
    return LrfPacket(seq, sim_time_ns, range_m, bool(valid))


class TimestampedLrfProtocol(TelemetryProtocolBase):
    """Change only LRF bytes; retain the EOT1 encoder on every other stream."""

    def encode(self, record: TelemetryRecord) -> Iterable[Datagram]:
        if record.kind == KIND_LRF:
            values = record.values
            return (Datagram(encode_lrf(LrfPacket(record.seq, record.sim_time_ns,
                                                  values.range_m, values.in_configured_range))),)
        return super().encode(record)

    def decode(self, datagram: bytes, channel: str) -> TelemetryRecord | None:
        """The paired client half: ELRF on the LRF channel, EOT1 everywhere else."""
        if channel == "lrf_range":
            packet = decode_lrf(datagram)
            # ELRF carries no RTP timestamp; 0 marks it as not transmitted.
            return TelemetryRecord(KIND_LRF, "lrf_range", packet.seq, packet.sim_time_ns, 0,
                                   LrfValues(packet.range_m, packet.in_configured_range))
        return super().decode(datagram, channel)


def encode_rate_command(seq: int, pan_rate_rad_s: float, tilt_rate_rad_s: float) -> bytes:
    return RATE_LAYOUT.pack(b"ERAT", VERSION, seq, pan_rate_rad_s, tilt_rate_rad_s)


class RateCommandProtocol(CommandProtocolBase):
    """A MOVE-only example. Reception simulation time still determines freshness."""

    def decode(self, data: bytes) -> CommandRequest:
        _, _, seq, pan, tilt = _unpack(RATE_LAYOUT, b"ERAT", data)
        # Semantic validation and freshness remain in the unchanged safety layer.
        return CommandRequest(COMMAND_MOVE, seq, pan, tilt)
