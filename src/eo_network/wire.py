"EOT1: the project's on-the-wire schema for everything that is not video."

from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum
from typing import Any, Final

MAGIC: Final = b"EOT1"
#: Version 2 added camera 3's active FOV to gimbal state (type 5).
VERSION: Final = 2
HEADER_BYTES: Final = 32

#: `!` is big-endian with no padding: 4s magic, B version, B type, H length,
#: Q seq, Q sim_time_ns, I rtp_timestamp, I crc32.
_HEADER_STRUCT: Final = struct.Struct("!4sBBHQQII")
assert _HEADER_STRUCT.size == HEADER_BYTES

#: Offset of the CRC field, which is zeroed while the CRC is computed.
_CRC_OFFSET: Final = 28


class MessageType(IntEnum):
    """Message types. Values are frozen: a receiver keys routing off them."""

    PAYLOAD_IMU = 1
    VEHICLE_IMU = 2
    LRF_RANGE = 3
    PAN_TILT_STATE = 4
    GIMBAL_STATE = 5
    CAMERA_METADATA = 6
    SENSOR_GEOMETRY = 7
    SCENE_TRUTH = 8          # debug only: scene truth for the oracle tracker
    COMMAND = 0x10


class CommandKind(IntEnum):
    'Inbound command opcodes.'

    MOVE = 1
    STOP = 2
    CENTER = 3
    FOV = 4


class WireError(ValueError):
    'A datagram that is not a well-formed EOT1 message.'

    def __init__(self, reason: str, detail: str) -> None:
        super().__init__(f"{reason}: {detail}")
        self.reason = reason
        self.detail = detail


@dataclass(frozen=True)
class Header:
    """The fixed 32-byte prefix of every EOT1 datagram."""

    message_type: MessageType
    seq: int
    sim_time_ns: int
    rtp_timestamp: int
    payload_bytes: int
    version: int = VERSION


def encode(message_type: MessageType, seq: int, sim_time_ns: int,
           rtp_timestamp: int, payload: bytes) -> bytes:
    """Frame one payload as a complete, CRC-covered EOT1 datagram."""
    if len(payload) > 0xFFFF:
        raise WireError("payload_too_large",
                        f"{len(payload)} bytes exceeds the 65535-byte length field.")
    # The sequence field is 64-bit; mask rather than fail, since a sample counter
    # that ran past 2**64 has bigger problems than this encoder.
    header = _HEADER_STRUCT.pack(
        MAGIC, VERSION, int(message_type), len(payload),
        seq & 0xFFFF_FFFF_FFFF_FFFF, sim_time_ns & 0xFFFF_FFFF_FFFF_FFFF,
        rtp_timestamp & 0xFFFF_FFFF, 0,
    )
    datagram = bytearray(header)
    datagram += payload
    crc = zlib.crc32(bytes(datagram)) & 0xFFFF_FFFF
    struct.pack_into("!I", datagram, _CRC_OFFSET, crc)
    return bytes(datagram)


def decode(datagram: bytes, *, verify_crc: bool = True) -> tuple[Header, bytes]:
    'Validate and split one datagram. Raises `WireError` with a counted reason.'
    if len(datagram) < HEADER_BYTES:
        raise WireError("short_datagram",
                        f"{len(datagram)} bytes cannot hold a {HEADER_BYTES}-byte header.")
    magic, version, raw_type, payload_bytes, seq, sim_time_ns, rtp_timestamp, crc =\
        _HEADER_STRUCT.unpack_from(datagram)
    if magic != MAGIC:
        raise WireError("bad_magic", f"expected {MAGIC!r}, got {magic!r}.")
    if version != VERSION:
        raise WireError("bad_version", f"expected version {VERSION}, got {version}.")
    try:
        message_type = MessageType(raw_type)
    except ValueError:
        raise WireError("unknown_message_type", f"type {raw_type} is not defined.") from None
    expected = HEADER_BYTES + payload_bytes
    if len(datagram) != expected:
        # Both truncation and trailing garbage land here. Neither is tolerated:
        # a length that disagrees with the datagram means the framing is wrong.
        raise WireError("length_mismatch",
                        f"header declares {payload_bytes} payload bytes ({expected} total) "
                        f"but the datagram is {len(datagram)} bytes.")
    if verify_crc:
        zeroed = bytearray(datagram)
        struct.pack_into("!I", zeroed, _CRC_OFFSET, 0)
        actual = zlib.crc32(bytes(zeroed)) & 0xFFFF_FFFF
        if actual != crc:
            raise WireError("bad_crc", f"declared 0x{crc:08x}, computed 0x{actual:08x}.")
    header = Header(message_type, seq, sim_time_ns, rtp_timestamp, payload_bytes, version)
    return header, datagram[HEADER_BYTES:]


# --------------------------------------------------------------------------
# Payload layouts
# --------------------------------------------------------------------------
# float64 throughout for physical quantities. These are small, low-rate streams
# (125 Hz IMU at 104 bytes is 13 kB/s), so nothing is bought by narrowing to
# float32 and a tracker differentiating an angle benefits from the full mantissa.

#: roll/pitch/yaw, angular rate xyz, linear acceleration xyz.
_IMU_STRUCT: Final = struct.Struct("!9d")
#: range in metres, then a flag byte for the device-level in-range observation.
_LRF_STRUCT: Final = struct.Struct("!dB")
#: pan and tilt joint angles in radians.
_PAN_TILT_STRUCT: Final = struct.Struct("!2d")
#: camera_id, pixel format code, width, height, active horizontal FOV, RTP ssrc,
#: payload type. `frame_seq` lives in the header's seq field.
_CAMERA_META_STRUCT: Final = struct.Struct("!BBHHdIB")
#: 10 doubles, 3 enum bytes, a presence bitmask, last accepted seq, and the
#: accepted/rejected counters.
_GIMBAL_STATE_STRUCT: Final = struct.Struct("!10d4BqII")
#: kind, camera id, then the three float fields. Unused fields are zero.
_COMMAND_STRUCT: Final = struct.Struct("!BBH3d")
#: Sensor geometry is variable length: a version and frame count, then per frame
#: a length-prefixed ASCII name and parent, a flag byte, the translation and the
#: x/y/z/w quaternion, and the joint axis only when the flag says the frame is a
#: revolute joint.
_GEOMETRY_HEADER_STRUCT: Final = struct.Struct("!IB")
_GEOMETRY_POSE_STRUCT: Final = struct.Struct("!B3d4d")
_GEOMETRY_AXIS_STRUCT: Final = struct.Struct("!3d")
GEOMETRY_FLAG_JOINT: Final = 1 << 0
GEOMETRY_MAX_FRAMES: Final = 64
GEOMETRY_MAX_NAME_BYTES: Final = 64

#: Wire codes for the pixel format a camera stream carries.
PIXEL_CODE_YUYV422: Final = 1
PIXEL_CODE_YUYV422_MONO: Final = 2   # neutral chroma; luma plane is the image

#: `command_age_s`, `pan_rate_meas` and `tilt_rate_meas` are optional in
#: `GimbalStateReport`. A NaN would be ambiguous with a genuine computation
#: failure, so presence is carried explicitly in a bitmask.
GIMBAL_PRESENT_PAN_RATE_MEAS: Final = 1 << 0
GIMBAL_PRESENT_TILT_RATE_MEAS: Final = 1 << 1
GIMBAL_PRESENT_COMMAND_AGE: Final = 1 << 2


def encode_imu(rpy: tuple[float, float, float],
               angular_rate: tuple[float, float, float],
               acceleration: tuple[float, float, float]) -> bytes:
    return _IMU_STRUCT.pack(*rpy, *angular_rate, *acceleration)


def decode_imu(payload: bytes) -> dict[str, tuple[float, float, float]]:
    values = _unpack(_IMU_STRUCT, payload, "imu")
    return {
        "roll_pitch_yaw_rad": values[0:3],
        "angular_rate_rad_s": values[3:6],
        "linear_acceleration_m_s2": values[6:9],
    }


def encode_lrf(range_m: float, in_configured_range: bool) -> bytes:
    return _LRF_STRUCT.pack(range_m, 1 if in_configured_range else 0)


def decode_lrf(payload: bytes) -> dict[str, Any]:
    range_m, in_range = _unpack(_LRF_STRUCT, payload, "lrf")
    return {"range_m": range_m, "in_configured_range": bool(in_range)}


def encode_pan_tilt(pan_rad: float, tilt_rad: float) -> bytes:
    return _PAN_TILT_STRUCT.pack(pan_rad, tilt_rad)


def decode_pan_tilt(payload: bytes) -> dict[str, float]:
    pan_rad, tilt_rad = _unpack(_PAN_TILT_STRUCT, payload, "pan_tilt")
    return {"pan_rad": pan_rad, "tilt_rad": tilt_rad}


def encode_camera_metadata(camera_id: int, pixel_code: int, width_px: int, height_px: int,
                           active_fov_rad: float, ssrc: int, payload_type: int) -> bytes:
    return _CAMERA_META_STRUCT.pack(camera_id, pixel_code, width_px, height_px,
                                    active_fov_rad, ssrc, payload_type)


def decode_camera_metadata(payload: bytes) -> dict[str, Any]:
    camera_id, pixel_code, width, height, fov, ssrc, payload_type = _unpack(
        _CAMERA_META_STRUCT, payload, "camera_metadata")
    return {
        "camera_id": camera_id, "pixel_code": pixel_code,
        "width_px": width, "height_px": height,
        "active_fov_rad": fov, "ssrc": ssrc, "payload_type": payload_type,
    }


def encode_gimbal_state(pan_position_rad: float, tilt_position_rad: float,
                        pan_rate_cmd_rad_s: float, tilt_rate_cmd_rad_s: float,
                        pan_rate_meas_rad_s: float | None,
                        tilt_rate_meas_rad_s: float | None,
                        command_age_s: float | None,
                        active_fov_cam1_rad: float, active_fov_cam2_rad: float,
                        active_fov_cam3_rad: float,
                        pan_limit_state: int, tilt_limit_state: int, safety_state: int,
                        last_accepted_seq: int | None,
                        accepted_commands: int, rejected_commands: int) -> bytes:
    present = 0
    if pan_rate_meas_rad_s is not None:
        present |= GIMBAL_PRESENT_PAN_RATE_MEAS
    if tilt_rate_meas_rad_s is not None:
        present |= GIMBAL_PRESENT_TILT_RATE_MEAS
    if command_age_s is not None:
        present |= GIMBAL_PRESENT_COMMAND_AGE
    return _GIMBAL_STATE_STRUCT.pack(
        pan_position_rad, tilt_position_rad, pan_rate_cmd_rad_s, tilt_rate_cmd_rad_s,
        pan_rate_meas_rad_s or 0.0, tilt_rate_meas_rad_s or 0.0, command_age_s or 0.0,
        active_fov_cam1_rad, active_fov_cam2_rad, active_fov_cam3_rad,
        pan_limit_state, tilt_limit_state, safety_state, present,
        # -1 is a sentinel only in the presence of "no command accepted yet";
        # the field is signed so it cannot collide with a real sequence number.
        -1 if last_accepted_seq is None else last_accepted_seq,
        accepted_commands, rejected_commands,
    )


def decode_gimbal_state(payload: bytes) -> dict[str, Any]:
    values = _unpack(_GIMBAL_STATE_STRUCT, payload, "gimbal_state")
    present = values[13]
    return {
        "pan_position_rad": values[0], "tilt_position_rad": values[1],
        "pan_rate_cmd_rad_s": values[2], "tilt_rate_cmd_rad_s": values[3],
        "pan_rate_meas_rad_s": values[4] if present & GIMBAL_PRESENT_PAN_RATE_MEAS else None,
        "tilt_rate_meas_rad_s": values[5] if present & GIMBAL_PRESENT_TILT_RATE_MEAS else None,
        "command_age_s": values[6] if present & GIMBAL_PRESENT_COMMAND_AGE else None,
        "active_fov_cam1_rad": values[7], "active_fov_cam2_rad": values[8],
        "active_fov_cam3_rad": values[9],
        "pan_limit_state": values[10], "tilt_limit_state": values[11],
        "safety_state": values[12],
        "last_accepted_seq": None if values[14] < 0 else values[14],
        "accepted_commands": values[15], "rejected_commands": values[16],
    }


def _geometry_name(name: str, label: str) -> bytes:
    if not (name.isascii() and name.isprintable() and 0 < len(name) <= GEOMETRY_MAX_NAME_BYTES):
        raise WireError("bad_frame_name",
                        f"{label} {name!r} must be 1..{GEOMETRY_MAX_NAME_BYTES} printable ASCII bytes.")
    return bytes([len(name)]) + name.encode("ascii")


def encode_sensor_geometry(version: int, frames: Any) -> bytes:
    """`frames` are objects with name, parent, translation_m, rotation_xyzw, joint_axis."""
    frames = tuple(frames)
    if not 0 < len(frames) <= GEOMETRY_MAX_FRAMES:
        raise WireError("bad_frame_count",
                        f"{len(frames)} frames; expected 1..{GEOMETRY_MAX_FRAMES}.")
    payload = bytearray(_GEOMETRY_HEADER_STRUCT.pack(version & 0xFFFF_FFFF, len(frames)))
    for frame in frames:
        payload += _geometry_name(frame.name, "frame")
        payload += _geometry_name(frame.parent, "parent of")
        joint = frame.joint_axis is not None
        payload += _GEOMETRY_POSE_STRUCT.pack(GEOMETRY_FLAG_JOINT if joint else 0,
                                              *frame.translation_m, *frame.rotation_xyzw)
        if joint:
            payload += _GEOMETRY_AXIS_STRUCT.pack(*frame.joint_axis)
    return bytes(payload)


def _take(payload: bytes, offset: int, size: int) -> tuple[bytes, int]:
    if offset + size > len(payload):
        raise WireError("bad_payload_length",
                        f"sensor_geometry payload ends at byte {len(payload)}, "
                        f"needed {offset + size}.")
    return payload[offset:offset + size], offset + size


def decode_sensor_geometry(payload: bytes) -> dict[str, Any]:
    """Structural decode; names, flags, finiteness and exact length are enforced."""
    raw, offset = _take(payload, 0, _GEOMETRY_HEADER_STRUCT.size)
    version, count = _GEOMETRY_HEADER_STRUCT.unpack(raw)
    if not 0 < count <= GEOMETRY_MAX_FRAMES:
        raise WireError("bad_frame_count", f"{count} frames; expected 1..{GEOMETRY_MAX_FRAMES}.")
    frames = []
    for _ in range(count):
        names = []
        for label in ("frame", "parent"):
            raw, offset = _take(payload, offset, 1)
            raw, offset = _take(payload, offset, raw[0])
            if not raw or not raw.isascii() or not raw.decode("ascii").isprintable():
                raise WireError("bad_frame_name", f"{label} name {raw!r} is not printable ASCII.")
            names.append(raw.decode("ascii"))
        raw, offset = _take(payload, offset, _GEOMETRY_POSE_STRUCT.size)
        flags, *numbers = _GEOMETRY_POSE_STRUCT.unpack(raw)
        if flags & ~GEOMETRY_FLAG_JOINT:
            raise WireError("bad_frame_flags", f"undefined flag bits 0x{flags:02x}.")
        axis = None
        if flags & GEOMETRY_FLAG_JOINT:
            raw, offset = _take(payload, offset, _GEOMETRY_AXIS_STRUCT.size)
            axis = _GEOMETRY_AXIS_STRUCT.unpack(raw)
            numbers += axis
        if not all(map(math.isfinite, numbers)):
            raise WireError("non_finite_geometry", f"frame {names[0]!r} has a non-finite value.")
        frames.append({"name": names[0], "parent": names[1],
                       "translation_m": tuple(numbers[0:3]),
                       "rotation_xyzw": tuple(numbers[3:7]),
                       "joint_axis": None if axis is None else tuple(axis)})
    if offset != len(payload):
        raise WireError("bad_payload_length",
                        f"sensor_geometry has {len(payload) - offset} trailing bytes.")
    return {"version": version, "frames": frames}


# --------------------------------------------------------------------------
# Scene truth (debug only; type 8). One simulation step may span several
# datagrams ("parts"); every part repeats the poses and carries a contiguous
# slice of the targets, so each datagram stays within MAX_DATAGRAM_BYTES.
# --------------------------------------------------------------------------
#: part index, part count, total targets in the step, targets in this part, pose flags.
_TRUTH_HEADER_STRUCT: Final = struct.Struct("!BBHBB")
#: A world pose: translation, then the x/y/z/w quaternion.
_TRUTH_POSE_STRUCT: Final = struct.Struct("!3d4d")
#: class code, flags, position, yaw/pitch/bank, velocity, box centre, box half size.
_TRUTH_TARGET_STRUCT: Final = struct.Struct("!BB3d3d3d3d3d")
TRUTH_POSE_VEHICLE: Final = 1 << 0
TRUTH_POSE_SENSOR_HEAD: Final = 1 << 1
TRUTH_TARGET_VELOCITY: Final = 1 << 0
TRUTH_TARGET_BOX: Final = 1 << 1
#: Wire codes of the target classes (index + 1 into this tuple).
TRUTH_TARGET_CLASSES: Final = ("fleet", "traffic", "pedestrian")
TRUTH_MAX_ID_BYTES: Final = 32
TRUTH_MAX_TARGETS_PER_PART: Final = 8
TRUTH_MAX_PARTS: Final = 255
#: The largest datagram the project sends: a 1500-byte Ethernet MTU minus IPv4 and UDP headers.
MAX_DATAGRAM_BYTES: Final = 1472
assert (HEADER_BYTES + _TRUTH_HEADER_STRUCT.size + 2*_TRUTH_POSE_STRUCT.size
        + TRUTH_MAX_TARGETS_PER_PART*(1 + TRUTH_MAX_ID_BYTES + _TRUTH_TARGET_STRUCT.size)
        <= MAX_DATAGRAM_BYTES)


def scene_truth_part_count(target_count: int) -> int:
    """Datagrams one step with `target_count` targets needs (at least one)."""
    return max(1, -(-target_count // TRUTH_MAX_TARGETS_PER_PART))


def encode_scene_truth(part_index: int, part_count: int, total_targets: int,
                       vehicle: Any, sensor_head: Any, targets: Any) -> bytes:
    """One part. `vehicle`/`sensor_head`: objects with translation_m and rotation_xyzw,
    or None. `targets`: objects shaped like protocol.SceneTargetValues."""
    targets = tuple(targets)
    if not 0 < part_count <= TRUTH_MAX_PARTS or not 0 <= part_index < part_count:
        raise WireError("bad_part", f"part {part_index} of {part_count}.")
    if len(targets) > TRUTH_MAX_TARGETS_PER_PART or not len(targets) <= total_targets <= 0xFFFF:
        raise WireError("bad_target_count",
                        f"{len(targets)} targets in a part (at most {TRUTH_MAX_TARGETS_PER_PART}), "
                        f"{total_targets} in the step.")
    flags = ((TRUTH_POSE_VEHICLE if vehicle is not None else 0)
             | (TRUTH_POSE_SENSOR_HEAD if sensor_head is not None else 0))
    payload = bytearray(_TRUTH_HEADER_STRUCT.pack(part_index, part_count, total_targets,
                                                  len(targets), flags))
    for pose in (vehicle, sensor_head):
        if pose is not None:
            numbers = (*pose.translation_m, *pose.rotation_xyzw)
            if not all(map(math.isfinite, numbers)):
                raise WireError("non_finite_truth", "a tower pose has a non-finite value.")
            payload += _TRUTH_POSE_STRUCT.pack(*numbers)
    for target in targets:
        name = target.target_id
        if not (name.isascii() and name.isprintable() and 0 < len(name) <= TRUTH_MAX_ID_BYTES):
            raise WireError("bad_target_id",
                            f"target id {name!r} must be 1..{TRUTH_MAX_ID_BYTES} printable ASCII bytes.")
        if target.target_class not in TRUTH_TARGET_CLASSES:
            raise WireError("bad_target_class", f"target class {target.target_class!r}.")
        velocity, centre, half = target.velocity_m_s, target.box_centre_m, target.box_half_size_m
        box = centre is not None and half is not None
        target_flags = ((TRUTH_TARGET_VELOCITY if velocity is not None else 0)
                        | (TRUTH_TARGET_BOX if box else 0))
        numbers = (*target.position_m, *target.yaw_pitch_bank_rad, *(velocity or (0.0, 0.0, 0.0)),
                   *(centre if box else (0.0, 0.0, 0.0)), *(half if box else (0.0, 0.0, 0.0)))
        if not all(map(math.isfinite, numbers)):
            raise WireError("non_finite_truth", f"target {name!r} has a non-finite value.")
        payload += bytes([len(name)]) + name.encode("ascii")
        payload += _TRUTH_TARGET_STRUCT.pack(TRUTH_TARGET_CLASSES.index(target.target_class) + 1,
                                             target_flags, *numbers)
    return bytes(payload)


def _truth_take(payload: bytes, offset: int, size: int) -> tuple[bytes, int]:
    if offset + size > len(payload):
        raise WireError("bad_payload_length",
                        f"scene_truth payload ends at byte {len(payload)}, needed {offset + size}.")
    return payload[offset:offset + size], offset + size


def decode_scene_truth(payload: bytes) -> dict[str, Any]:
    """Structural decode of one part; ids, codes, flags and exact length are enforced."""
    raw, offset = _truth_take(payload, 0, _TRUTH_HEADER_STRUCT.size)
    part_index, part_count, total, count, flags = _TRUTH_HEADER_STRUCT.unpack(raw)
    if not 0 < part_count or not part_index < part_count:
        raise WireError("bad_part", f"part {part_index} of {part_count}.")
    if count > TRUTH_MAX_TARGETS_PER_PART or count > total:
        raise WireError("bad_target_count", f"{count} targets in a part, {total} in the step.")
    if flags & ~(TRUTH_POSE_VEHICLE | TRUTH_POSE_SENSOR_HEAD):
        raise WireError("bad_truth_flags", f"undefined pose flag bits 0x{flags:02x}.")
    poses: dict[str, Any] = {}
    for name, bit in (("vehicle", TRUTH_POSE_VEHICLE), ("sensor_head", TRUTH_POSE_SENSOR_HEAD)):
        poses[name] = None
        if flags & bit:
            raw, offset = _truth_take(payload, offset, _TRUTH_POSE_STRUCT.size)
            numbers = _TRUTH_POSE_STRUCT.unpack(raw)
            if not all(map(math.isfinite, numbers)):
                raise WireError("non_finite_truth", f"{name} pose has a non-finite value.")
            poses[name] = {"translation_m": numbers[0:3], "rotation_xyzw": numbers[3:7]}
    targets = []
    for _ in range(count):
        raw, offset = _truth_take(payload, offset, 1)
        raw, offset = _truth_take(payload, offset, raw[0])
        if not raw or not raw.isascii() or not raw.decode("ascii").isprintable():
            raise WireError("bad_target_id", f"target id {raw!r} is not printable ASCII.")
        target_id = raw.decode("ascii")
        raw, offset = _truth_take(payload, offset, _TRUTH_TARGET_STRUCT.size)
        code, target_flags, *numbers = _TRUTH_TARGET_STRUCT.unpack(raw)
        if not 1 <= code <= len(TRUTH_TARGET_CLASSES):
            raise WireError("bad_target_class", f"class code {code}.")
        if target_flags & ~(TRUTH_TARGET_VELOCITY | TRUTH_TARGET_BOX):
            raise WireError("bad_truth_flags", f"undefined target flag bits 0x{target_flags:02x}.")
        if not all(map(math.isfinite, numbers)):
            raise WireError("non_finite_truth", f"target {target_id!r} has a non-finite value.")
        box = bool(target_flags & TRUTH_TARGET_BOX)
        targets.append({"target_id": target_id, "target_class": TRUTH_TARGET_CLASSES[code - 1],
                        "position_m": tuple(numbers[0:3]), "yaw_pitch_bank_rad": tuple(numbers[3:6]),
                        "velocity_m_s": tuple(numbers[6:9]) if target_flags & TRUTH_TARGET_VELOCITY else None,
                        "box_centre_m": tuple(numbers[9:12]) if box else None,
                        "box_half_size_m": tuple(numbers[12:15]) if box else None})
    if offset != len(payload):
        raise WireError("bad_payload_length", f"scene_truth has {len(payload) - offset} trailing bytes.")
    return {"part_index": part_index, "part_count": part_count, "total_targets": total,
            **poses, "targets": targets}


def encode_command(kind: CommandKind, *, pan_rate_rad_s: float = 0.0,
                   tilt_rate_rad_s: float = 0.0, camera_id: int = 0,
                   fov_rad: float = 0.0) -> bytes:
    return _COMMAND_STRUCT.pack(int(kind), camera_id, 0,
                                pan_rate_rad_s, tilt_rate_rad_s, fov_rad)


def decode_command(payload: bytes) -> dict[str, Any]:
    "Structural decode only. Whether the *values* are acceptable is EO's."
    raw_kind, camera_id, _reserved, pan_rate, tilt_rate, fov_rad = _unpack(
        _COMMAND_STRUCT, payload, "command")
    try:
        kind = CommandKind(raw_kind)
    except ValueError:
        raise WireError("unknown_command_kind", f"opcode {raw_kind} is not defined.") from None
    return {
        "kind": kind, "camera_id": camera_id,
        "pan_rate_rad_s": pan_rate, "tilt_rate_rad_s": tilt_rate, "fov_rad": fov_rad,
    }


def _unpack(layout: struct.Struct, payload: bytes, label: str) -> tuple[Any, ...]:
    if len(payload) != layout.size:
        raise WireError("bad_payload_length",
                        f"{label} payload is {len(payload)} bytes, expected {layout.size}.")
    return layout.unpack(payload)


#: Payload size for each fixed-length message type, for a receiver that wants to
#: validate length before dispatching. Derived from the structs so it cannot
#: drift. SENSOR_GEOMETRY is variable length and absent here.
PAYLOAD_BYTES: Final = {
    MessageType.PAYLOAD_IMU: _IMU_STRUCT.size,
    MessageType.VEHICLE_IMU: _IMU_STRUCT.size,
    MessageType.LRF_RANGE: _LRF_STRUCT.size,
    MessageType.PAN_TILT_STATE: _PAN_TILT_STRUCT.size,
    MessageType.GIMBAL_STATE: _GIMBAL_STATE_STRUCT.size,
    MessageType.CAMERA_METADATA: _CAMERA_META_STRUCT.size,
    MessageType.COMMAND: _COMMAND_STRUCT.size,
}
