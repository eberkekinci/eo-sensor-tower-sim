"""The vehicle's frame tree and tower fields, owned by configuration.

`config/towers.yaml` (tower types and the towers the vehicle carries) and
`config/sensors.yaml` (camera catalog, vehicle IMU) are the single source of
truth for the structure. Two things are derived from them here, so they cannot
disagree:

* `load_tower_geometry` builds the frame tree the simulator publishes on the
  sensor_geometry stream (`docs/reference/frames-and-units.md` frame names);
* `tower_proto_fields` and `vehicle_imu_proto_fields` give the EoSensorTower and
  EoVehicleImu field values the launcher writes into the world it runs
  (`apply_vehicle_layout`), so the simulated structure is the published one.
"""
from __future__ import annotations

import json
import math
import re
import zlib
from pathlib import Path
from typing import Any, Callable, Final, Mapping, Sequence


from eo_network.protocol import GeometryFrameValues, SensorGeometryValues

Vector = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]   # x, y, z, w

IDENTITY: Final[Quaternion] = (0.0, 0.0, 0.0, 1.0)

#: Sensors every tower carries on its sensor head besides its cameras, as
#: (frame name, legacy sensors path, PROTO field prefix).
HEAD_SENSORS: Final = (
    ("payload_imu", ("imus", "payload_imu"), "payloadImuMount"),
    ("lrf_range", ("lrf", "lrf_range"), "lrfMount"),
)
VEHICLE_IMU: Final = ("vehicle_imu", ("imus", "vehicle_imu"))

#: The PROTO's camera slots, one per camera id; a catalog camera always uses its id's slot.
CAMERA_SLOTS: Final = (1, 2, 3)
_SLOT_PARTS: Final = (("Present", "SFBool"), ("Name", "SFString"),
                      ("MountTranslation", "SFVec3f"), ("MountRotation", "SFRotation"),
                      ("DefaultFovRad", "SFFloat"), ("MinFovRad", "SFFloat"), ("MaxFovRad", "SFFloat"))

#: Type-owned physical fields: (PROTO field, kind, path in the resolved tower type).
#: tower_base and mast masses are declared but have no Physics node to apply them.
PHYSICAL_FIELDS: Final = (
    ("towerBaseSize", "SFVec3f", ("structure", "tower_base", "size_m")),
    ("mastSize", "SFVec3f", ("structure", "mast", "size_m")),
    ("panBodySize", "SFVec3f", ("structure", "pan_body", "size_m")),
    ("panBodyMassKg", "SFFloat", ("structure", "pan_body", "mass_kg")),
    ("panBodyInertiaMatrix", "MFVec3f", ("structure", "pan_body", "inertia_matrix_kg_m2")),
    ("tiltBodySize", "SFVec3f", ("structure", "tilt_assembly", "body_size_m")),
    ("sensorHeadSize", "SFVec3f", ("structure", "tilt_assembly", "sensor_head_size_m")),
    ("tiltAssemblyMassKg", "SFFloat", ("structure", "tilt_assembly", "mass_kg")),
    ("tiltAssemblyInertiaMatrix", "MFVec3f", ("structure", "tilt_assembly", "inertia_matrix_kg_m2")),
    ("panJointDampingNms", "SFFloat", ("damping", "pan_damping")),
    ("tiltJointDampingNms", "SFFloat", ("damping", "tilt_damping")),
    ("panMotorMaxTorqueNm", "SFFloat", ("motors", "pan_motor", "max_torque_nm")),
    ("panMotorMaxVelocityRadS", "SFFloat", ("motors", "pan_motor", "max_velocity_rad_s")),
    ("tiltMotorMaxTorqueNm", "SFFloat", ("motors", "tilt_motor", "max_torque_nm")),
    ("tiltMotorMaxVelocityRadS", "SFFloat", ("motors", "tilt_motor", "max_velocity_rad_s")),
)

#: Every EoSensorTower field the launcher owns, with its VRML kind. A world that sets one is refused.
TOWER_FIELD_KINDS: Final[dict[str, str]] = {
    "translation": "SFVec3f", "rotation": "SFRotation",
    "panAnchor": "SFVec3f", "panAxis": "SFVec3f", "tiltAnchor": "SFVec3f", "tiltAxis": "SFVec3f",
    "sensorHeadTranslation": "SFVec3f",
    **{f"{prefix}{part}": kind for _, _, prefix in HEAD_SENSORS
       for part, kind in (("Translation", "SFVec3f"), ("Rotation", "SFRotation"))},
    **{f"cam{slot}{part}": kind for slot in CAMERA_SLOTS for part, kind in _SLOT_PARTS},
    **{name: kind for name, kind, _ in PHYSICAL_FIELDS},
    "devicePrefix": "SFString",
}
MANAGED_PROTO_FIELDS: Final = tuple(TOWER_FIELD_KINDS)
#: Every EoVehicleImu field the launcher owns.
VEHICLE_IMU_FIELD_KINDS: Final[dict[str, str]] = {"translation": "SFVec3f", "rotation": "SFRotation"}
#: The EoSensorTower towerName default: a world that omits towerName holds this tower.
DEFAULT_TOWER_NAME: Final = "tower_a"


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


def _layout(root: Path):
    from eo_acquisition.config_loader import ConfigError, load_layout

    try:
        return load_layout(root)
    except (OSError, ConfigError) as error:
        raise GeometryConfigError(f"cannot read the tower geometry configuration: {error}") from error


def _translated(tower, build: Callable[[], Any]) -> Any:
    """Run `build`, rewriting legacy config paths in its error to towers.yaml keys."""
    try:
        return build()
    except GeometryConfigError as error:
        from eo_acquisition.layout import translate_legacy_paths
        raise GeometryConfigError(translate_legacy_paths(str(error), tower)) from None


def _camera_order(layout, tower) -> list[str]:
    return sorted(tower.cameras, key=lambda name: layout.cameras[name].camera_id)


def _frames(root: Path) -> list[GeometryFrameValues]:
    layout = _layout(root)
    frames: list[GeometryFrameValues] = []
    for tower in layout.towers:
        sensors, gimbal = layout.legacy_documents(tower)
        frames += _translated(tower, lambda: _tower_frames(
            gimbal, sensors, _camera_order(layout, tower), tower.frame_prefix, layout.mount_frame(tower)))
    sensors, _ = layout.legacy_documents(layout.towers[0])
    name, path = VEHICLE_IMU
    translation, rotation = _mount(sensors, path, "vehicle")
    frames.append(GeometryFrameValues(name, "vehicle", translation, rotation))
    return frames


def _tower_frames(gimbal: Any, sensors: Any, cameras: Sequence[str], prefix: str = "",
                  parent: str = "vehicle") -> list[GeometryFrameValues]:
    source = "config/gimbal.yaml"   # legacy label; _translated rewrites it
    tower = ("gimbal", "tower")
    base_axis_angle = _vector(gimbal, (*tower, "vehicle_to_tower_base_rotation_axis_angle"), source, 4)
    frames = [
        GeometryFrameValues(
            f"{prefix}tower_base", parent,
            _vector(gimbal, (*tower, "vehicle_to_tower_base_translation_m"), source),
            quaternion_from_axis_angle(base_axis_angle[:3], base_axis_angle[3])),
        GeometryFrameValues(
            f"{prefix}pan", f"{prefix}tower_base", _vector(gimbal, (*tower, "anchors", "pan_m"), source), IDENTITY,
            _unit(_vector(gimbal, ("gimbal", "axes", "pan_axis"), source), f"{source}: gimbal.axes.pan_axis")),
        GeometryFrameValues(
            f"{prefix}tilt", f"{prefix}pan", _vector(gimbal, (*tower, "anchors", "tilt_m"), source), IDENTITY,
            _unit(_vector(gimbal, ("gimbal", "axes", "tilt_axis"), source), f"{source}: gimbal.axes.tilt_axis")),
        GeometryFrameValues(
            f"{prefix}sensor_head", f"{prefix}tilt",
            _vector(gimbal, (*tower, "tilt_assembly", "sensor_head_translation_m"), source), IDENTITY),
    ]
    head = [(name, ("cameras", name)) for name in cameras]
    head += [(name, path) for name, path, _ in HEAD_SENSORS]
    for name, path in head:
        translation, rotation = _mount(sensors, path, "sensor_head")
        frames.append(GeometryFrameValues(f"{prefix}{name}", f"{prefix}sensor_head", translation, rotation))
    return frames


def home_poses(frames: Sequence[GeometryFrameValues]) -> dict[str, tuple[Vector, Quaternion]]:
    """Every frame's pose in the vehicle frame with the joints at zero (home)."""
    by_name = {frame.name: frame for frame in frames}
    poses: dict[str, tuple[Vector, Quaternion]] = {"vehicle": ((0.0, 0.0, 0.0), IDENTITY)}

    def pose(name: str) -> tuple[Vector, Quaternion]:
        if name not in poses:
            frame = by_name[name]
            poses[name] = compose(pose(frame.parent), (frame.translation_m, frame.rotation_xyzw))
        return poses[name]
    for name in by_name:
        pose(name)
    return poses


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


def tower_geometries(root: Path) -> dict[str, SensorGeometryValues]:
    """The frame tree each tower's port block publishes, by tower in layout order.

    A tower's tree holds its own frames, every frame that carries them (a riding
    or stacked tower's carrying chain) and the vehicle-level frames, in the full
    tree's order. Three towers' full tree is larger than one datagram, so each
    block gets its own tree. With one tower it is the full tree, byte for byte.
    """
    layout = _layout(root)
    frames = _frames(root)
    by_name = {frame.name: frame for frame in frames}
    owned = {}
    for tower in layout.towers:
        sensors, gimbal = layout.legacy_documents(tower)
        owned[tower.name] = {frame.name for frame in _tower_frames(
            gimbal, sensors, _camera_order(layout, tower), tower.frame_prefix, layout.mount_frame(tower))}
    shared = set(by_name).difference(*owned.values())
    trees = {}
    for tower in layout.towers:
        keep = set(owned[tower.name]) | shared
        for name in list(keep):
            parent = by_name[name].parent
            while parent in by_name and parent not in keep:
                keep.add(parent)
                parent = by_name[parent].parent
        subset = tuple(frame for frame in frames if frame.name in keep)
        trees[tower.name] = SensorGeometryValues(geometry_version(subset), subset)
    return trees


def _sfvec(values: Sequence[float]) -> str:
    return " ".join(f"{value:.12g}" for value in values)


def _rotation(q: Quaternion) -> str:
    return _sfvec(axis_angle_from_quaternion(q))


def _exact(value: float) -> str:
    """Shortest text that reads back as the same double (repr), for values not rounded before."""
    return repr(float(value))


def _number(value: Any, label: str, minimum: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise GeometryConfigError(f"{label} must be a finite number.")
    if minimum is not None and value < minimum:
        raise GeometryConfigError(f"{label} must be at least {minimum:g}.")
    return float(value)


def _physical(tower, kind: str, path: Sequence[str]) -> str:
    value: Any = tower.resolved
    label = f"config/towers.yaml: tower {tower.name!r} ({tower.type_name}): {'.'.join(path)}"
    for key in path:
        if not isinstance(value, dict) or key not in value:
            raise GeometryConfigError(f"{label} is required.")
        value = value[key]
    if kind == "SFFloat":
        return _exact(_number(value, label, 0.0))
    if kind == "SFVec3f":
        if not isinstance(value, list) or len(value) != 3:
            raise GeometryConfigError(f"{label} must be 3 numbers.")
        return " ".join(_exact(_number(item, label, 0.0)) for item in value)
    rows = value if isinstance(value, list) and len(value) == 2 else None
    if rows is None or not all(isinstance(row, list) and len(row) == 3 for row in rows):
        raise GeometryConfigError(f"{label} must be two rows of 3 numbers.")
    return "[ " + ", ".join(" ".join(_exact(_number(item, label)) for item in row) for row in rows) + " ]"


def _fov(section: Mapping[str, Any], camera: str) -> tuple[float, float, float]:
    label = f"config/sensors.yaml: cameras.{camera}.fov_horizontal_deg"
    fov = section.get("fov_horizontal_deg")
    if not isinstance(fov, dict):
        raise GeometryConfigError(f"{label} is required.")
    default = fov.get("default", fov.get("fixed"))
    values = [_number(value, f"{label}.{key}", 0.0)
              for key, value in (("default/fixed", default), ("min", fov.get("min")), ("max", fov.get("max")))]
    return tuple(math.radians(value) for value in values)


def _tower_fields(layout, tower, frames: Mapping[str, GeometryFrameValues]) -> dict[str, str]:
    prefix = tower.frame_prefix
    # A riding tower's node sits in its parent's sensor head (headSlot) and takes
    # its mount pose there. Every other node sits in the vehicle's children, so a
    # tower fixed on another's base takes its base pose in the vehicle frame.
    if tower.mount.rides:
        base_t, base_q = frames[f"{prefix}tower_base"].translation_m, frames[f"{prefix}tower_base"].rotation_xyzw
    else:
        base_t, base_q = home_poses(tuple(frames.values()))[f"{prefix}tower_base"]
    fields = {
        "translation": _sfvec(base_t),
        "rotation": _rotation(base_q),
        "panAnchor": _sfvec(frames[f"{prefix}pan"].translation_m),
        "panAxis": _sfvec(frames[f"{prefix}pan"].joint_axis),
        "tiltAnchor": _sfvec(frames[f"{prefix}tilt"].translation_m),
        "tiltAxis": _sfvec(frames[f"{prefix}tilt"].joint_axis),
        "sensorHeadTranslation": _sfvec(frames[f"{prefix}sensor_head"].translation_m),
    }
    for name, _, field_prefix in HEAD_SENSORS:
        fields[f"{field_prefix}Translation"] = _sfvec(frames[f"{prefix}{name}"].translation_m)
        fields[f"{field_prefix}Rotation"] = _rotation(frames[f"{prefix}{name}"].rotation_xyzw)
    carried = {layout.cameras[name].camera_id: name for name in tower.cameras}
    for slot in CAMERA_SLOTS:
        camera = carried.get(slot)
        fields[f"cam{slot}Present"] = "TRUE" if camera else "FALSE"
        if camera is None:
            continue       # the slot's Camera node is not built; its other fields are unused
        frame = frames[f"{prefix}{camera}"]
        default, minimum, maximum = _fov(layout.cameras[camera].section, camera)
        fields.update({
            f"cam{slot}Name": f'"{camera}"',
            f"cam{slot}MountTranslation": _sfvec(frame.translation_m),
            f"cam{slot}MountRotation": _rotation(frame.rotation_xyzw),
            f"cam{slot}DefaultFovRad": _exact(default),
            f"cam{slot}MinFovRad": _exact(minimum),
            f"cam{slot}MaxFovRad": _exact(maximum),
        })
    for name, kind, path in PHYSICAL_FIELDS:
        fields[name] = _physical(tower, kind, path)
    fields["devicePrefix"] = f'"{tower.device_prefix}"'
    assert set(fields) <= set(TOWER_FIELD_KINDS)
    return fields


def tower_proto_fields(root: Path) -> dict[str, dict[str, str]]:
    """Per tower name: EoSensorTower field values, as Webots VRML text, for every managed field.

    A camera slot the tower does not carry gets only `cam<n>Present FALSE`.
    """
    layout = _layout(root)
    frames = {frame.name: frame for frame in _frames(root)}
    return {tower.name: _tower_fields(layout, tower, frames) for tower in layout.towers}


def vehicle_imu_proto_fields(root: Path) -> dict[str, str]:
    """EoVehicleImu field values (vehicle frame), as Webots VRML text."""
    imu = next(frame for frame in _frames(root) if frame.name == VEHICLE_IMU[0])
    return {"translation": _sfvec(imu.translation_m), "rotation": _rotation(imu.rotation_xyzw)}


# ---------------------------------------------------------------- the world
def _blocks(text: str, proto: str, world: Path) -> list[tuple[int, int]]:
    """Start (just after `{`) and end (at the matching `}`) of every `proto` node."""
    blocks = []
    for match in re.finditer(rf"\b{proto}\s*\{{", text):
        start, depth = match.end(), 1
        for index in range(start, len(text)):
            character = text[index]
            if character in "{[":
                depth += 1
            elif character in "}]":
                depth -= 1
                if depth == 0:
                    blocks.append((start, index))
                    break
        else:
            raise GeometryConfigError(f"{world}: an {proto} node is not closed.")
    return blocks


def _node_fields(text: str, start: int, end: int) -> dict[str, str]:
    """Fields set directly on a node (nested nodes are skipped): name -> rest of the line."""
    fields, depth = {}, 0
    for line in text[start:end].splitlines():
        stripped = line.split("#", 1)[0].strip()
        if depth == 0 and stripped:
            match = re.match(r"([A-Za-z_][A-Za-z0-9_]*)\s*(.*)", stripped)
            if match:
                fields[match.group(1)] = match.group(2)
        depth += stripped.count("{") + stripped.count("[") - stripped.count("}") - stripped.count("]")
    return fields


def world_tower_fields(text: str, world: Path) -> set[str]:
    """Field names set directly on the world's tower nodes."""
    return {name for start, end in _blocks(text, "EoSensorTower", world)
            for name in _node_fields(text, start, end)}


def _world_towers(text: str, world: Path) -> dict[str, tuple[int, int]]:
    """Every EoSensorTower node, keyed by its towerName (omitted: the PROTO default)."""
    towers: dict[str, tuple[int, int]] = {}
    for start, end in _blocks(text, "EoSensorTower", world):
        value = _node_fields(text, start, end).get("towerName")
        match = re.fullmatch(r'"([^"\\]*)"', value) if value is not None else None
        if value is not None and match is None:
            raise GeometryConfigError(f"{world}: towerName {value} must be one quoted name.")
        name = match.group(1) if match else DEFAULT_TOWER_NAME
        if name in towers:
            raise GeometryConfigError(f"{world}: two EoSensorTower nodes are named {name!r}.")
        towers[name] = (start, end)
    return towers


def _vehicle_imu_block(text: str, world: Path) -> tuple[int, int]:
    blocks = _blocks(text, "EoVehicleImu", world)
    if len(blocks) != 1:
        raise GeometryConfigError(
            f"{world}: expected exactly one EoVehicleImu node, found {len(blocks)}. Put "
            f"`DEF EO_VEHICLE_IMU EoVehicleImu {{ }}` in the vehicle's extensionSlot (the vehicle "
            f"IMU is no longer part of EoSensorTower).")
    return blocks[0]


def tower_def(index: int, name: str) -> str:
    """The DEF of a tower's node: `EO_SENSOR_TOWER` for the first tower (the world's
    own node), `EO_SENSOR_TOWER_<NAME>` for the towers the launcher adds."""
    return "EO_SENSOR_TOWER" if index == 0 else f"EO_SENSOR_TOWER_{name.upper()}"


def check_world_geometry(world: Path, root: Path) -> None:
    """Refuse a world whose towers differ from the layout or that sets managed fields itself.

    The world holds the layout's first tower (`DEF EO_SENSOR_TOWER`); the launcher
    adds the others as copies of it (`apply_vehicle_layout`). A world may hold
    them itself, but never a tower the layout does not name.
    """
    text = world.read_text(encoding="utf-8")
    towers = _world_towers(text, world)
    owned = sorted(world_tower_fields(text, world) & set(TOWER_FIELD_KINDS))
    start, end = _vehicle_imu_block(text, world)
    owned += [f"EoVehicleImu.{name}" for name in sorted(_node_fields(text, start, end))
              if name in VEHICLE_IMU_FIELD_KINDS]
    if owned:
        raise GeometryConfigError(
            f"{world}: the world sets {', '.join(owned)}, but these are owned by "
            f"config/towers.yaml and config/sensors.yaml. Remove those fields from the world and "
            f"change the configuration instead.")
    wanted = [tower.name for tower in _layout(root).towers]
    extra = sorted(set(towers) - set(wanted))
    parts = ([f"config/towers.yaml's first tower is {wanted[0]!r} but the world has no EoSensorTower "
              f"with that towerName"] if wanted[0] not in towers else [])
    parts += [f"the world's EoSensorTower {extra} is not in config/towers.yaml"] if extra else []
    if parts:
        raise GeometryConfigError(f"{world}: " + "; ".join(parts) + ".")


def _add_tower_copies(text: str, world: Path, root: Path) -> str:
    """Add a copy of the world's first tower node for every layout tower it lacks.

    A copy keeps the first node's world-set fields (stops, anti-aliasing, ...)
    with its own towerName and DEF. It goes next to the first node in the same
    slot, or, for a tower riding another's sensor head, into that tower's
    headSlot.
    """
    layout = _layout(root)
    towers = _world_towers(text, world)
    start, end = towers[layout.towers[0].name]
    body = re.sub(r'(?m)^[ \t]*towerName[ \t]+"[^"\n]*"[ \t]*\n?', "", text[start:end])
    line = text[text.rfind("\n", 0, start) + 1:start]
    pad = line[:len(line) - len(line.lstrip())]

    def node(index: int, tower, indent: str) -> str:
        lines = body.rstrip().replace("\n", "\n" + indent[len(pad):]) if indent != pad else body.rstrip()
        return (f"\n{indent}DEF {tower_def(index, tower.name)} EoSensorTower {{\n{indent}  towerName \"{tower.name}\""
                f"{lines}\n{indent}}}")
    missing = [(index, tower) for index, tower in enumerate(layout.towers) if tower.name not in towers]
    copies = "".join(node(index, tower, pad) for index, tower in missing if not tower.mount.rides)
    text = text[:end + 1] + copies + text[end + 1:]
    from eo_runtime import placement

    frames = load_tower_geometry(root).frames
    for index, tower in missing:
        if tower.mount.rides:
            parent_start, _ = _world_towers(text, world)[tower.mount.parent_tower]
            inner = pad + "    "
            spacer = placement.spacer_box(layout, tower, frames)
            shape = "" if spacer is None else _mount_solid(
                spacer_def(tower.name), f"{tower.name} spacer", [(spacer[0], 0.0, spacer[1])], inner)
            slot = f"\n{pad}  headSlot [{node(index, tower, inner)}{shape}\n{pad}  ]"
            text = text[:parent_start] + slot + text[parent_start:]
    return text


def spacer_def(name: str) -> str:
    """The DEF of the spacer the launcher draws under riding tower `name`."""
    return f"EO_TOWER_SPACER_{name.upper()}"


def bracket_def(name: str) -> str:
    """The DEF of the bracket the launcher draws under stacked tower `name`."""
    return f"EO_TOWER_BRACKET_{name.upper()}"


def _mount_solid(def_name: str, name: str, boxes: Sequence[tuple], pad: str) -> str:
    """A launcher-drawn mount (bracket or spacer) as a Solid: aluminium boxes, each
    (centre, yaw, size) in the carrying frame, with matching collision boxes. With no
    joint, Webots merges its mass into the body that carries it (the vehicle, or a
    lower tower's tilt assembly)."""
    def placed(box: tuple, inner: str) -> str:
        centre, yaw, size = box
        geometry = f"Box {{ size {_sfvec(size)} }}"
        return (f"Pose {{ translation {_sfvec(centre)} rotation 0 0 1 {yaw:.12g} children [ "
                f"{f'{inner}{geometry} }}' if inner else geometry} ] }}")
    look = "Shape { appearance PBRAppearance { baseColor 0.22 0.25 0.28 roughness 0.55 metalness 0.4 } geometry "
    shapes = "".join(f"\n{pad}    {placed(box, look)}" for box in boxes)
    bounds = "".join(f"\n{pad}      {placed(box, '')}" for box in boxes)
    from eo_runtime.placement import MOUNT_DENSITY_KG_M3
    return (f"\n{pad}DEF {def_name} Solid {{\n{pad}  name \"{name}\"\n{pad}  children [{shapes}\n{pad}  ]"
            f"\n{pad}  boundingObject Group {{\n{pad}    children [{bounds}\n{pad}    ]\n{pad}  }}"
            f"\n{pad}  physics Physics {{ density {MOUNT_DENSITY_KG_M3:g} }}\n{pad}}}")


def _add_brackets(text: str, world: Path, root: Path) -> str:
    """Add each stacked tower's bracket (placement.bracket_parts) after the last tower
    node: a Solid in the vehicle frame (_mount_solid)."""
    from eo_runtime import placement

    layout = _layout(root)
    frames = load_tower_geometry(root).frames
    towers = _world_towers(text, world)
    end = max(stop for _, stop in towers.values())
    line = text[text.rfind("\n", 0, towers[layout.towers[0].name][0]) + 1:towers[layout.towers[0].name][0]]
    pad = line[:len(line) - len(line.lstrip())]
    nodes = ""
    for tower in layout.towers:
        parts = placement.bracket_parts(layout, tower, frames)
        if not parts:
            continue
        nodes += _mount_solid(bracket_def(tower.name), f"{tower.name} bracket", [
            ((part.x, part.y, (part.z_min + part.z_max) / 2), part.yaw,
             (2 * part.half_x, 2 * part.half_y, part.z_max - part.z_min)) for part in parts], pad)
    return text[:end + 1] + nodes + text[end + 1:]


def apply_vehicle_layout(world: Path, root: Path) -> None:
    """Write the configured towers, stacked towers' brackets and the vehicle IMU into
    the (temporary) launch world."""
    check_world_geometry(world, root)
    text = _add_brackets(_add_tower_copies(world.read_text(encoding="utf-8"), world, root), world, root)
    fields = tower_proto_fields(root)
    inserts = [(start, fields[name]) for name, (start, _) in _world_towers(text, world).items()]
    inserts.append((_vehicle_imu_block(text, world)[0], vehicle_imu_proto_fields(root)))
    for start, values in sorted(inserts, reverse=True):
        lines = "".join(f"\n    {name} {value}" for name, value in values.items())
        text = text[:start] + lines + text[start:]
    world.write_text(text, encoding="utf-8")


# ------------------------------------------------------------ the live scene
def _parse(kind: str, text: str) -> Any:
    if kind == "SFBool":
        return text == "TRUE"
    if kind == "SFString":
        return text[1:-1]
    if kind == "SFFloat":
        return float(text)
    if kind == "MFVec3f":
        return tuple(tuple(float(v) for v in row.split()) for row in text.strip("[] ").split(","))
    return tuple(float(value) for value in text.split())


def _same(kind: str, expected: Any, actual: Any) -> bool:
    if kind in ("SFBool", "SFString"):
        return expected == actual
    if kind == "SFRotation":
        actual = tuple(float(value) for value in actual)
        if len(actual) != 4:
            return False
        a = quaternion_from_axis_angle(expected[:3], expected[3])
        b = quaternion_from_axis_angle(actual[:3], actual[3])
        return abs(sum(x * y for x, y in zip(a, b))) >= 1.0 - 1e-9
    if kind == "SFFloat":
        return abs(float(expected) - float(actual)) <= 1e-9
    if kind == "MFVec3f":
        return (len(actual) == len(expected)
                and all(_same("SFVec3f", row, tuple(got)) for row, got in zip(expected, actual)))
    actual = tuple(float(value) for value in actual)
    return len(actual) == len(expected) and all(abs(x - y) <= 1e-9 for x, y in zip(expected, actual))


def _shown(kind: str, value: Any) -> str:
    if kind == "SFBool":
        return "TRUE" if value else "FALSE"
    if kind == "SFString":
        return repr(value)
    if kind == "SFFloat":
        return f"{float(value):g}"
    if kind == "MFVec3f":
        return ", ".join(_shown("SFVec3f", row) for row in value)
    return " ".join(f"{float(v):g}" for v in value)


#: `read(field, kind)` returns a live field value: a sequence of floats (SFVec3f,
#: SFRotation), a float, a sequence of 3-float rows (MFVec3f), a bool or a str.
FieldReader = Callable[[str, str], Any]


def geometry_mismatches(root: Path, towers: Mapping[str, FieldReader],
                        vehicle_imu: FieldReader | None) -> list[str]:
    """Managed fields whose live scene value differs from configuration.

    `towers` maps each scene tower's towerName to its field reader. Rotations
    compare as orientations, so equivalent axis/angle spellings match.
    """
    problems = []
    configured = tower_proto_fields(root)
    problems += [f"tower {name!r} of config/towers.yaml is not in the scene"
                 for name in configured if name not in towers]
    problems += [f"the scene's tower {name!r} is not in config/towers.yaml"
                 for name in towers if name not in configured]
    checks = [(f"{name}.", towers[name], fields, TOWER_FIELD_KINDS)
              for name, fields in configured.items() if name in towers]
    if vehicle_imu is None:
        problems.append("the scene has no EO_VEHICLE_IMU node")
    else:
        checks.append(("EoVehicleImu.", vehicle_imu, vehicle_imu_proto_fields(root), VEHICLE_IMU_FIELD_KINDS))
    for label, read, fields, kinds in checks:
        for name, text in fields.items():
            kind = kinds[name]
            expected, actual = _parse(kind, text), read(name, kind)
            if not _same(kind, expected, actual):
                problems.append(f"{label}{name} is {_shown(kind, actual)} in the world but "
                                f"{_shown(kind, expected)} in configuration")
    return problems
