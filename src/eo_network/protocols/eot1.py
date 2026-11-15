"EOT1 — the project's default protocol. Byte-for-byte what EO shipped."

from __future__ import annotations

from typing import Any, Final, Iterable

from .. import wire
from ..protocol import (
    KIND_CAMERA_METADATA,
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


#:
#: Declared explicitly here, in the protocol layer, rather than derived from the
#: enums themselves. Deriving them would make the wire encoding depend on
#: declaration order in `eo_gimbal_control.safety`, so inserting a state would
#: silently renumber every state after it for every existing receiver.
#:
#: The cost of an explicit table is that it can fall out of step with the enums,
#: so `verify_enum_coverage()` below closes that gap and the unit tests call it.
#: An unmapped value still encodes as 255 rather than raising, because a
#: diagnostic field must never be able to kill a telemetry stream at runtime.
LIMIT_STATE_CODES: Final = {
    "ok": 0, "approach_min": 1, "at_min": 2, "approach_max": 3, "at_max": 4,
}
SAFETY_STATE_CODES: Final = {
    "startup_zero": 0, "active": 1, "timeout_decay": 2, "timed_out": 3,
    "stopped": 4, "centering": 5,
}
UNKNOWN_ENUM_CODE: Final = 255

#: Stream name -> EOT1 message type for the two IMUs, which share a record kind.
_IMU_MESSAGE_TYPES: Final = {
    "payload_imu": wire.MessageType.PAYLOAD_IMU,
    "vehicle_imu": wire.MessageType.VEHICLE_IMU,
}

_COMMAND_KINDS: Final = {
    wire.CommandKind.MOVE: COMMAND_MOVE,
    wire.CommandKind.STOP: COMMAND_STOP,
    wire.CommandKind.CENTER: COMMAND_CENTER,
    wire.CommandKind.FOV: COMMAND_FOV,
}


def verify_enum_coverage() -> None:
    'Fail if a EO state has no wire code.'
    from eo_gimbal_control.safety import LimitState, SafetyState

    missing = [f"LimitState.{member.name} ({member.value!r})"
               for member in LimitState if member.value not in LIMIT_STATE_CODES]
    missing += [f"SafetyState.{member.name} ({member.value!r})"
                for member in SafetyState if member.value not in SAFETY_STATE_CODES]
    if missing:
        raise ValueError(
            "gimbal state enum values have no network wire code: "
            + ", ".join(missing)
            + ". Add them to LIMIT_STATE_CODES / SAFETY_STATE_CODES in "
              "src/eo_network/protocols/eot1.py with NEW code values (never "
              "reuse or renumber an existing one) and record the change in "
              "docs/interface_contract.md §6.5."
        )


def _enum_value(value: Any) -> str:
    return str(getattr(value, "value", value))


def limit_code(value: Any) -> int:
    return LIMIT_STATE_CODES.get(_enum_value(value), UNKNOWN_ENUM_CODE)


def safety_code(value: Any) -> int:
    return SAFETY_STATE_CODES.get(_enum_value(value), UNKNOWN_ENUM_CODE)


class Eot1TelemetryProtocol(TelemetryProtocolBase):
    """Encode every published record as one EOT1 datagram on its own stream."""

    def describe(self) -> str:
        return "EOT1 v1, big-endian, 32-byte header, CRC32 (docs/interface_contract.md §6)"

    def encode(self, record: TelemetryRecord) -> Iterable[Datagram]:
        message_type, payload = self._payload(record)
        return (Datagram(wire.encode(message_type, record.seq, record.sim_time_ns,
                                     record.rtp_timestamp, payload)),)

    def _payload(self, record: TelemetryRecord) -> tuple[wire.MessageType, bytes]:
        values = record.values
        if record.kind == KIND_IMU:
            message_type = _IMU_MESSAGE_TYPES.get(record.stream)
            if message_type is None:
                raise ValueError(
                    f"EOT1 has no message type for IMU stream {record.stream!r}; "
                    f"known: {', '.join(sorted(_IMU_MESSAGE_TYPES))}.")
            return message_type, wire.encode_imu(
                values.roll_pitch_yaw_rad, values.angular_rate_rad_s,
                values.linear_acceleration_m_s2)
        if record.kind == KIND_ENCODER:
            return wire.MessageType.PAN_TILT_STATE, wire.encode_pan_tilt(
                values.pan_rad, values.tilt_rad)
        if record.kind == KIND_LRF:
            return wire.MessageType.LRF_RANGE, wire.encode_lrf(
                values.range_m, values.in_configured_range)
        if record.kind == KIND_CAMERA_METADATA:
            pixel_code = (wire.PIXEL_CODE_YUYV422_MONO if values.monochrome
                          else wire.PIXEL_CODE_YUYV422)
            return wire.MessageType.CAMERA_METADATA, wire.encode_camera_metadata(
                camera_id=values.camera_id, pixel_code=pixel_code,
                width_px=values.width_px, height_px=values.height_px,
                active_fov_rad=values.active_fov_rad, ssrc=values.ssrc,
                payload_type=values.payload_type)
        if record.kind == KIND_GIMBAL_STATE:
            return wire.MessageType.GIMBAL_STATE, wire.encode_gimbal_state(
                pan_position_rad=values.pan_position_rad,
                tilt_position_rad=values.tilt_position_rad,
                pan_rate_cmd_rad_s=values.pan_rate_cmd_rad_s,
                tilt_rate_cmd_rad_s=values.tilt_rate_cmd_rad_s,
                pan_rate_meas_rad_s=values.pan_rate_meas_rad_s,
                tilt_rate_meas_rad_s=values.tilt_rate_meas_rad_s,
                command_age_s=values.command_age_s,
                active_fov_cam1_rad=values.active_fov_cam1_rad,
                active_fov_cam2_rad=values.active_fov_cam2_rad,
                pan_limit_state=limit_code(values.pan_limit_state),
                tilt_limit_state=limit_code(values.tilt_limit_state),
                safety_state=safety_code(values.safety_state),
                last_accepted_seq=values.last_accepted_seq,
                accepted_commands=values.accepted_commands,
                rejected_commands=values.rejected_commands)
        raise ValueError(f"EOT1 has no encoding for record kind {record.kind!r}.")


class Eot1CommandProtocol(CommandProtocolBase):
    'Decode one EOT1 command datagram.'

    def __init__(self, verify_crc: bool = True) -> None:
        self.verify_crc = verify_crc

    def describe(self) -> str:
        return f"EOT1 v1 commands, CRC {'verified' if self.verify_crc else 'not verified'}"

    def decode(self, datagram: bytes) -> CommandRequest | None:
        try:
            header, payload = wire.decode(datagram, verify_crc=self.verify_crc)
            if header.message_type is not wire.MessageType.COMMAND:
                raise wire.WireError(
                    "wrong_message_type",
                    f"the command channel accepts only {wire.MessageType.COMMAND.name}, "
                    f"got {header.message_type.name}.")
            fields = wire.decode_command(payload)
        except wire.WireError as error:
            raise ProtocolError(error.reason, error.detail) from None
        return CommandRequest(
            kind=_COMMAND_KINDS[fields["kind"]],
            seq=header.seq,
            pan_rate_rad_s=fields["pan_rate_rad_s"],
            tilt_rate_rad_s=fields["tilt_rate_rad_s"],
            camera_id=fields["camera_id"],
            fov_rad=fields["fov_rad"],
        )
