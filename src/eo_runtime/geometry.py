"""The tower's frame tree, owned by configuration and published to clients.

`config/towers.yaml` (tower mount, joint anchors and axes, sensor head,
head-sensor mounts) and `config/sensors.yaml` (camera catalog and mounts, vehicle
IMU) are the single source of truth for the tower's structure. Two things are derived from them here, so they cannot
disagree:

* `load_tower_geometry` builds the frame tree the simulator publishes on the
  sensor_geometry stream (`docs/reference/frames-and-units.md` frame names);
* `tower_proto_fields` gives the EoSensorTower PROTO field values the launcher
  writes into the world it runs, so the simulated structure is the published one.
"""
from __future__ import annotations

import json
import math
import re
import zlib
from pathlib import Path
from typing import Any, Callable, Final, Sequence


from eo_network.protocol import GeometryFrameValues, SensorGeometryValues

Vector = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]   # x, y, z, w

IDENTITY: Final[Quaternion] = (0.0, 0.0, 0.0, 1.0)

#: Sensors mounted on the sensor head, as (frame name, sensors.yaml path, PROTO field prefix).
HEAD_SENSORS: Final = (
    ("cam1", ("cameras", "cam1"), "cam1Mount"),
    ("cam2", ("cameras", "cam2"), "cam2Mount"),
    ("cam3", ("cameras", "cam3"), "cam3Mount"),
    ("payload_imu", ("imus", "payload_imu"), "payloadImuMount"),
    ("lrf_range", ("lrf", "lrf_range"), "lrfMount"),
)
VEHICLE_IMU: Final = ("vehicle_imu", ("imus", "vehicle_imu"), "vehicleImuMount")

#: Every EoSensorTower field the launcher owns. A world that sets one itself is refused.
MANAGED_PROTO_FIELDS: Final = (
    "translation", "rotation", "panAnchor", "panAxis", "tiltAnchor", "tiltAxis",
    "sensorHeadTranslation",
    *(f"{prefix}{part}" for _, _, prefix in (*HEAD_SENSORS, VEHICLE_IMU)
      for part in ("Translation", "Rotation")),
)


class GeometryConfigError(ValueError):
    """The configured tower structure is missing, malformed or not buildable."""


# ---------------------------------------------------------------- rigid math
def quaternion_from_axis_angle(axis: Sequence[float], angle: float) -> Quaternion:
    norm = math.sqrt(sum(value * value for value in axis))
    if not math.isfinite(norm) or norm < 1e-12 or not math.isfinite(angle):
        raise GeometryConfigError(f"rotation axis {list(axis)} / angle {angle} is not a valid rotation.")
    half = angle / 2.0
    scale = math.sin(half) / norm
    return (axis[0] * scale, axis[1] * scale, axis[2] * scale, math.cos(half))


def axis_angle_from_quaternion(q: Quaternion) -> tuple[float, float, float, float]:
    x, y, z, w = q
    w = max(-1.0, min(1.0, w))
    angle = 2.0 * math.acos(w)
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-12:
        return (0.0, 0.0, 1.0, 0.0)          # Webots' identity spelling
    return (x / s, y / s, z / s, angle)


def quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quaternion_conjugate(q: Quaternion) -> Quaternion:
    return (-q[0], -q[1], -q[2], q[3])


def rotate(q: Quaternion, v: Sequence[float]) -> Vector:
    x, y, z, _ = quaternion_multiply(quaternion_multiply(q, (v[0], v[1], v[2], 0.0)),
                                     quaternion_conjugate(q))
    return (x, y, z)


def compose(parent: tuple[Vector, Quaternion], child: tuple[Vector, Quaternion]) -> tuple[Vector, Quaternion]:
    """Pose of `child` (given in parent's frame) in the parent's own parent frame."""
    (pt, pq), (ct, cq) = parent, child
    moved = rotate(pq, ct)
    return ((pt[0] + moved[0], pt[1] + moved[1], pt[2] + moved[2]), quaternion_multiply(pq, cq))


def invert(pose: tuple[Vector, Quaternion]) -> tuple[Vector, Quaternion]:
    translation, q = pose
    inverse = quaternion_conjugate(q)
    moved = rotate(inverse, translation)
    return ((-moved[0], -moved[1], -moved[2]), inverse)


# ------------------------------------------------------------ configuration
def _get(document: Any, path: Sequence[str], source: str) -> Any:
    value = document
    for key in path:
        if not isinstance(value, dict) or key not in value:
            raise GeometryConfigError(f"{source}: {'.'.join(path)} is required for the tower geometry.")
        value = value[key]
    return value


def _vector(document: Any, path: Sequence[str], source: str, size: int = 3) -> tuple[float, ...]:
    value = _get(document, path, source)
    if (not isinstance(value, list) or len(value) != size
            or not all(isinstance(item, (int, float)) and not isinstance(item, bool)
                       and math.isfinite(item) for item in value)):
        raise GeometryConfigError(f"{source}: {'.'.join(path)} must be {size} finite numbers.")
    return tuple(float(item) for item in value)


def _unit(vector: Sequence[float], label: str) -> Vector:
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < 1e-12:
        raise GeometryConfigError(f"{label} must be a non-zero axis.")
    return (vector[0] / norm, vector[1] / norm, vector[2] / norm)


def _mount(sensors: Any, path: Sequence[str], parent: str) -> tuple[Vector, Quaternion]:
    source = "config/sensors.yaml"
    frame = _get(sensors, (*path, "frame"), source)
    if frame != parent:
        # The PROTO places this device inside `parent`; moving it to another body
        # is a structural change the PROTO, not this configuration, must make.
        raise GeometryConfigError(
            f"{source}: {'.'.join(path)}.frame is {frame!r}, but the EoSensorTower PROTO "
            f"mounts this device on {parent!r}.")
    translation = _vector(sensors, (*path, "mount", "translation_m"), source)
    axis_angle = _vector(sensors, (*path, "mount", "rotation_axis_angle"), source, 4)
    return translation, quaternion_from_axis_angle(axis_angle[:3], axis_angle[3])


def _read(root: Path) -> tuple[Any, Any, Any]:
    """`(gimbal, sensors, tower)`: the layout's one tower in the pre-layout shapes."""
    from eo_acquisition.config_loader import ConfigError, load_layout

    try:
        layout = load_layout(root)
        sensors, gimbal = layout.legacy_documents()
    except (OSError, ConfigError) as error:
        raise GeometryConfigError(f"cannot read the tower geometry configuration: {error}") from error
    return gimbal, sensors, layout.only_tower()


def _frames(root: Path) -> list[GeometryFrameValues]:
    gimbal, sensors, tower = _read(root)
    try:
        return _tower_frames(gimbal, sensors)
    except GeometryConfigError as error:
        from eo_acquisition.layout import translate_legacy_paths
        raise GeometryConfigError(translate_legacy_paths(str(error), tower)) from None


def _tower_frames(gimbal: Any, sensors: Any) -> list[GeometryFrameValues]:
    source = "config/gimbal.yaml"   # legacy label; _frames translates it
    tower = ("gimbal", "tower")
    base_axis_angle = _vector(gimbal, (*tower, "vehicle_to_tower_base_rotation_axis_angle"), source, 4)
    frames = [
        GeometryFrameValues(
            "tower_base", "vehicle",
            _vector(gimbal, (*tower, "vehicle_to_tower_base_translation_m"), source),
            quaternion_from_axis_angle(base_axis_angle[:3], base_axis_angle[3])),
        GeometryFrameValues(
            "pan", "tower_base", _vector(gimbal, (*tower, "anchors", "pan_m"), source), IDENTITY,
            _unit(_vector(gimbal, ("gimbal", "axes", "pan_axis"), source), f"{source}: gimbal.axes.pan_axis")),
        GeometryFrameValues(
            "tilt", "pan", _vector(gimbal, (*tower, "anchors", "tilt_m"), source), IDENTITY,
            _unit(_vector(gimbal, ("gimbal", "axes", "tilt_axis"), source), f"{source}: gimbal.axes.tilt_axis")),
        GeometryFrameValues(
            "sensor_head", "tilt",
            _vector(gimbal, (*tower, "tilt_assembly", "sensor_head_translation_m"), source), IDENTITY),
    ]
    for name, path, _ in HEAD_SENSORS:
        translation, rotation = _mount(sensors, path, "sensor_head")
        frames.append(GeometryFrameValues(name, "sensor_head", translation, rotation))
    name, path, _ = VEHICLE_IMU
    translation, rotation = _mount(sensors, path, "vehicle")
    frames.append(GeometryFrameValues(name, "vehicle", translation, rotation))
    return frames


def geometry_version(frames: Sequence[GeometryFrameValues]) -> int:
    """CRC32 of the frame tree: changes whenever any frame value changes."""
    canonical = json.dumps([[frame.name, frame.parent, list(frame.translation_m),
                             list(frame.rotation_xyzw),
                             None if frame.joint_axis is None else list(frame.joint_axis)]
                            for frame in frames], separators=(",", ":"))
    return zlib.crc32(canonical.encode("ascii")) & 0xFFFF_FFFF


def load_tower_geometry(root: Path) -> SensorGeometryValues:
    frames = _frames(root)
    return SensorGeometryValues(geometry_version(frames), tuple(frames))


def _sfvec(values: Sequence[float]) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def tower_proto_fields(root: Path) -> dict[str, str]:
    """EoSensorTower field values, as Webots VRML text, for every managed field."""
    frames = {frame.name: frame for frame in _frames(root)}

    def rotation(q: Quaternion) -> str:
        return _sfvec(axis_angle_from_quaternion(q))

    base = frames["tower_base"]
    fields = {
        "translation": _sfvec(base.translation_m),
        "rotation": rotation(base.rotation_xyzw),
        "panAnchor": _sfvec(frames["pan"].translation_m),
        "panAxis": _sfvec(frames["pan"].joint_axis),
        "tiltAnchor": _sfvec(frames["tilt"].translation_m),
        "tiltAxis": _sfvec(frames["tilt"].joint_axis),
        "sensorHeadTranslation": _sfvec(frames["sensor_head"].translation_m),
    }
    for name, _, prefix in HEAD_SENSORS:
        fields[f"{prefix}Translation"] = _sfvec(frames[name].translation_m)
        fields[f"{prefix}Rotation"] = rotation(frames[name].rotation_xyzw)
    # The PROTO nests the vehicle IMU inside the tower-base Pose, while the
    # configuration gives it in the vehicle frame: convert vehicle -> tower base.
    name, _, prefix = VEHICLE_IMU
    imu = frames[name]
    local = compose(invert((base.translation_m, base.rotation_xyzw)),
                    (imu.translation_m, imu.rotation_xyzw))
    fields[f"{prefix}Translation"] = _sfvec(local[0])
    fields[f"{prefix}Rotation"] = rotation(local[1])
    assert set(fields) == set(MANAGED_PROTO_FIELDS)
    return fields


# ---------------------------------------------------------------- the world
_TOWER_OPEN: Final = re.compile(r"\bEoSensorTower\s*\{")


def _tower_block(text: str, world: Path) -> tuple[int, int]:
    """Start (just after `{`) and end (at the matching `}`) of the one tower node."""
    matches = list(_TOWER_OPEN.finditer(text))
    if len(matches) != 1:
        raise GeometryConfigError(f"{world}: expected exactly one EoSensorTower node, found {len(matches)}.")
    start = matches[0].end()
    depth = 1
    for index in range(start, len(text)):
        character = text[index]
        if character in "{[":
            depth += 1
        elif character in "}]":
            depth -= 1
            if depth == 0:
                return start, index
    raise GeometryConfigError(f"{world}: the EoSensorTower node is not closed.")


def world_tower_fields(text: str, world: Path) -> set[str]:
    """Field names set directly on the tower node (nested nodes are skipped)."""
    start, end = _tower_block(text, world)
    names, depth = set(), 0
    for line in text[start:end].splitlines():
        stripped = line.split("#", 1)[0].strip()
        if depth == 0 and stripped:
            match = re.match(r"[A-Za-z_][A-Za-z0-9_]*", stripped)
            if match:
                names.add(match.group())
        depth += stripped.count("{") + stripped.count("[") - stripped.count("}") - stripped.count("]")
    return names


def check_world_geometry(world: Path) -> None:
    """Refuse a world that sets tower geometry itself: configuration owns it."""
    owned = sorted(world_tower_fields(world.read_text(encoding="utf-8"), world) & set(MANAGED_PROTO_FIELDS))
    if owned:
        raise GeometryConfigError(
            f"{world}: EoSensorTower sets {', '.join(owned)}, but the tower geometry is owned by "
            f"config/towers.yaml and config/sensors.yaml. Remove those fields from the world and "
            f"change the configuration instead.")


def apply_tower_geometry(world: Path, root: Path) -> None:
    """Write the configured geometry into the (temporary) launch world's tower node."""
    check_world_geometry(world)
    text = world.read_text(encoding="utf-8")
    start, _ = _tower_block(text, world)
    lines = "".join(f"\n    {name} {value}" for name, value in tower_proto_fields(root).items())
    world.write_text(text[:start] + lines + text[start:], encoding="utf-8")


def _is_rotation(field: str) -> bool:
    return field == "rotation" or field.endswith("Rotation")


def geometry_mismatches(root: Path, read_field: Callable[[str], Sequence[float]]) -> list[str]:
    """Managed fields whose live scene value differs from configuration.

    `read_field(name)` returns the running world's SFVec3f or SFRotation value.
    Rotations compare as orientations, so equivalent axis/angle spellings match.
    """
    problems = []
    for name, text in tower_proto_fields(root).items():
        expected = tuple(float(value) for value in text.split())
        actual = tuple(float(value) for value in read_field(name))
        if _is_rotation(name):
            a = quaternion_from_axis_angle(expected[:3], expected[3])
            b = quaternion_from_axis_angle(actual[:3], actual[3])
            same = abs(sum(x * y for x, y in zip(a, b))) >= 1.0 - 1e-9
        else:
            same = len(actual) == 3 and all(abs(x - y) <= 1e-9 for x, y in zip(expected, actual))
        if not same:
            problems.append(f"{name} is {' '.join(f'{v:g}' for v in actual)} in the world but "
                            f"{' '.join(f'{v:g}' for v in expected)} in configuration")
    return problems
