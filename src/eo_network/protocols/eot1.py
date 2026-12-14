"EOT1 — the project's default protocol. Byte-for-byte what EO shipped."

from __future__ import annotations

from typing import Any, Final, Iterable

from eo_acquisition import device_table as dt

from .. import wire
from ..protocol import (
    KIND_CAMERA_METADATA,
    KIND_ENCODER,
    KIND_GIMBAL_STATE,
    KIND_IMU,
    KIND_LRF,
    KIND_SCENE_TRUTH,
    KIND_SENSOR_GEOMETRY,
    COMMAND_CENTER,
    COMMAND_FOV,
    COMMAND_MOVE,
    COMMAND_STOP,
    CommandProtocolBase,
    CameraMetadataValues,
    CommandRequest,
    Datagram,
    EncoderValues,
    GeometryFrameValues,
    GimbalStateValues,
    ImuValues,
    LrfValues,
    ProtocolError,
    SceneTargetValues,
    SceneTruthValues,
    SensorGeometryValues,
    TelemetryProtocolBase,
    WorldPoseValues,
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

#: Decoding: message type -> (record kind, stream) for the self-describing types.
_DECODED_STREAMS: Final = {
    wire.MessageType.PAYLOAD_IMU: (KIND_IMU, "payload_imu"),
    wire.MessageType.VEHICLE_IMU: (KIND_IMU, "vehicle_imu"),
    wire.MessageType.PAN_TILT_STATE: (KIND_ENCODER, "pan_tilt_state"),
    wire.MessageType.LRF_RANGE: (KIND_LRF, "lrf_range"),
    wire.MessageType.GIMBAL_STATE: (KIND_GIMBAL_STATE, "gimbal_state"),
    wire.MessageType.SENSOR_GEOMETRY: (KIND_SENSOR_GEOMETRY, "sensor_geometry"),
    wire.MessageType.SCENE_TRUTH: (KIND_SCENE_TRUTH, "scene_truth"),
}
#: Wire camera ID N is catalog camera `camN`. The decoder accepts every catalog
#: ID; which cameras a tower carries is the layout's business, not the wire's.
_CAMERA_STREAMS: Final = dt.CAMERA_NAMES
_LIMIT_STATES: Final = {code: name for name, code in LIMIT_STATE_CODES.items()}
_SAFETY_STATES: Final = {code: name for name, code in SAFETY_STATE_CODES.items()}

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
              "docs/reference/protocols.md §6.5."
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
        return f"EOT1 v{wire.VERSION}, big-endian, 32-byte header, CRC32 (docs/reference/protocols.md §6)"

    def encode(self, record: TelemetryRecord) -> Iterable[Datagram]:
        if record.kind == KIND_SCENE_TRUTH:
            return tuple(Datagram(wire.encode(wire.MessageType.SCENE_TRUTH, record.seq, record.sim_time_ns,
                                              record.rtp_timestamp, payload))
                         for payload in scene_truth_payloads(record.values))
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
        if record.kind == KIND_SENSOR_GEOMETRY:
            return wire.MessageType.SENSOR_GEOMETRY, wire.encode_sensor_geometry(
                values.version, values.frames)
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
                active_fov_cam3_rad=values.active_fov_cam3_rad,
                pan_limit_state=limit_code(values.pan_limit_state),
                tilt_limit_state=limit_code(values.tilt_limit_state),
                safety_state=safety_code(values.safety_state),
                last_accepted_seq=values.last_accepted_seq,
                accepted_commands=values.accepted_commands,
                rejected_commands=values.rejected_commands)
        raise ValueError(f"EOT1 has no encoding for record kind {record.kind!r}.")

    def decode(self, datagram: bytes, channel: str) -> TelemetryRecord:
        """Client side. EOT1 is self-describing, so `channel` is not needed."""
        try:
            header, payload = wire.decode(datagram)
            message_type = header.message_type
            if message_type is wire.MessageType.CAMERA_METADATA:
                fields = wire.decode_camera_metadata(payload)
                if not 1 <= fields["camera_id"] <= len(_CAMERA_STREAMS):
                    raise wire.WireError("bad_camera_id", f"camera {fields['camera_id']} is not defined.")
                kind, stream = KIND_CAMERA_METADATA, _CAMERA_STREAMS[fields["camera_id"] - 1]
                values: Any = CameraMetadataValues(
                    camera_id=fields["camera_id"], stream=stream,
                    monochrome=fields["pixel_code"] == wire.PIXEL_CODE_YUYV422_MONO,
                    width_px=fields["width_px"], height_px=fields["height_px"],
                    active_fov_rad=fields["active_fov_rad"], ssrc=fields["ssrc"],
                    payload_type=fields["payload_type"])
            elif message_type in _DECODED_STREAMS:
                kind, stream = _DECODED_STREAMS[message_type]
                values = _decode_values(kind, payload)
            else:
                raise wire.WireError("wrong_message_type",
                                     f"{message_type.name} is not a telemetry message.")
        except wire.WireError as error:
            raise ProtocolError(error.reason, error.detail) from None
        return TelemetryRecord(kind=kind, stream=stream, seq=header.seq,
                               sim_time_ns=header.sim_time_ns,
                               rtp_timestamp=header.rtp_timestamp, values=values)


def scene_truth_payloads(values: SceneTruthValues) -> list[bytes]:
    """EOT1 payloads of one scene_truth record: the targets split, in order, into
    parts of at most wire.TRUTH_MAX_TARGETS_PER_PART. A record that already is
    one part (part_count > 1) is encoded as that part."""
    targets = tuple(values.targets)
    if values.part_count > 1:
        return [wire.encode_scene_truth(values.part_index, values.part_count, len(targets),
                                        values.vehicle, values.sensor_head, targets)]
    count = wire.scene_truth_part_count(len(targets))
    size = wire.TRUTH_MAX_TARGETS_PER_PART
    return [wire.encode_scene_truth(index, count, len(targets), values.vehicle, values.sensor_head,
                                    targets[index*size:(index + 1)*size]) for index in range(count)]


def _decode_scene_truth(payload: bytes) -> SceneTruthValues:
    fields = wire.decode_scene_truth(payload)
    poses = {name: None if fields[name] is None else WorldPoseValues(**fields[name])
             for name in ("vehicle", "sensor_head")}
    return SceneTruthValues(targets=tuple(SceneTargetValues(**t) for t in fields["targets"]),
                            part_index=fields["part_index"], part_count=fields["part_count"], **poses)


def _decode_values(kind: str, payload: bytes) -> Any:
    if kind == KIND_SCENE_TRUTH:
        return _decode_scene_truth(payload)
    if kind == KIND_IMU:
        fields = wire.decode_imu(payload)
        return ImuValues(**{name: tuple(value) for name, value in fields.items()})
    if kind == KIND_ENCODER:
        return EncoderValues(**wire.decode_pan_tilt(payload))
    if kind == KIND_LRF:
        return LrfValues(**wire.decode_lrf(payload))
    if kind == KIND_SENSOR_GEOMETRY:
        fields = wire.decode_sensor_geometry(payload)
        return SensorGeometryValues(fields["version"], tuple(
            GeometryFrameValues(**frame) for frame in fields["frames"]))
    fields = wire.decode_gimbal_state(payload)
    fields["pan_limit_state"] = _LIMIT_STATES.get(fields["pan_limit_state"], "unknown")
    fields["tilt_limit_state"] = _LIMIT_STATES.get(fields["tilt_limit_state"], "unknown")
    fields["safety_state"] = _SAFETY_STATES.get(fields["safety_state"], "unknown")
    return GimbalStateValues(**fields)


class Eot1CommandProtocol(CommandProtocolBase):
    'Decode one EOT1 command datagram.'

    def __init__(self, verify_crc: bool = True) -> None:
        self.verify_crc = verify_crc

    def describe(self) -> str:
        return f"EOT1 v{wire.VERSION} commands, CRC {'verified' if self.verify_crc else 'not verified'}"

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
