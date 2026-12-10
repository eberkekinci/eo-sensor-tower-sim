"""The vehicle layout: tower types, the towers the vehicle carries, the camera catalog.

`config/towers.yaml` declares tower types (everything a tower is) and towers
(a copy of a type on the vehicle, its mount, the catalog cameras it carries,
its port block and overrides of its type). `config/sensors.yaml` holds the
camera catalog and the vehicle IMU. `build_layout` validates both documents
into one `VehicleLayout` (docs/reference/requirements.md, "Towers and cameras").

A layout carries one to three towers (three cameras in total bound the tower
count). A tower mounts on the vehicle or on an earlier tower: on its base
(`tower_a/tower_base`, fixed to the vehicle; the lower pan and tilt never move
it) or on its sensor head (`tower_a/sensor_head`, riding the lower pan and tilt;
its own joints move only when commanded).
"""
from __future__ import annotations

import copy
import math
import re
from dataclasses import dataclass
from typing import Any, Final, Mapping

TOWERS_FILE: Final = "config/towers.yaml"
SENSORS_FILE: Final = "config/sensors.yaml"
MAX_CAMERAS: Final = 3
CAMERA_IDS: Final = (1, 2, 3)
#: Gimbal state reports the active FOV of these cameras in fixed fields.
COMMANDABLE_CAMERA_IDS: Final = (1, 2)
VEHICLE_PARENT: Final = "vehicle"
#: The frames of an earlier tower another tower may mount on: its base (fixed to
#: the vehicle) or its sensor head (rides the lower tower's pan and tilt).
BASE_MOUNT: Final = "tower_base"
HEAD_MOUNT: Final = "sensor_head"
STACK_FRAMES: Final = (BASE_MOUNT, HEAD_MOUNT)
#: Every tower carries at least one of the three cameras.
MAX_TOWERS: Final = 3
_NAME: Final = re.compile(r"[a-z][a-z0-9_]*\Z")
_TOWER_KEYS: Final = frozenset({"type", "mount", "cameras", "port_block", "overrides"})
_REQUIRED_TOWER_KEYS: Final = _TOWER_KEYS - {"overrides"}
_MOUNT_KEYS: Final = frozenset({"parent", "translation_m", "rotation_axis_angle"})
#: Tower-type sections that become gimbal.yaml's top-level sections for the
#: existing policy and acquisition builders.
_GIMBAL_SECTIONS: Final = ("limits", "axes", "motors", "damping", "rate_command_range",
                           "command_safety", "limit_approach", "center", "queues")
_TYPE_KEYS: Final = frozenset({"structure", "sensors", *_GIMBAL_SECTIONS})
_TYPE_SENSORS: Final = frozenset({"payload_imu", "lrf_range", "pan_position_sensor",
                                  "tilt_position_sensor"})


class LayoutError(ValueError):
    """The layout configuration is invalid; the message names the file and path."""


@dataclass(frozen=True)
class Mount:
    #: "vehicle", or "<tower>/tower_base" / "<tower>/sensor_head" of an earlier tower.
    parent: str

    @property
    def parent_tower(self) -> str | None:
        return None if self.parent == VEHICLE_PARENT else self.parent.split("/", 1)[0]

    @property
    def rides(self) -> bool:
        """True for a tower on another tower's sensor head (moved by its pan and tilt)."""
        return self.parent.endswith("/" + HEAD_MOUNT)
    translation_m: tuple[float, float, float]
    rotation_axis_angle: tuple[float, float, float, float]


@dataclass(frozen=True)
class CameraSpec:
    """One catalog camera: its name, fixed camera ID and raw catalog section."""

    name: str
    camera_id: int
    section: Mapping[str, Any]


@dataclass(frozen=True)
class TowerSpec:
    """One tower: its type with this tower's overrides already applied."""

    name: str
    type_name: str
    mount: Mount
    cameras: tuple[str, ...]
    port_block: int
    #: Prepended to every device name and frame name; "" in port block 0.
    device_prefix: str
    frame_prefix: str
    #: The tower type after overrides: structure, sensors and policy sections.
    resolved: Mapping[str, Any]
    #: Per-camera mount overrides for this tower (camera name -> mount section).
    camera_mounts: Mapping[str, Mapping[str, Any]]


@dataclass(frozen=True)
class VehicleLayout:
    towers: tuple[TowerSpec, ...]
    cameras: Mapping[str, CameraSpec]
    vehicle_imu: Mapping[str, Any]

    def parent_tower(self, tower: TowerSpec) -> TowerSpec | None:
        """The tower `tower` is mounted on; None on the vehicle."""
        name = tower.mount.parent_tower
        return None if name is None else next(other for other in self.towers if other.name == name)

    def mount_frame(self, tower: TowerSpec) -> str:
        """The frame name `tower`'s base is mounted in: "vehicle" or a frame of the parent
        tower with its prefix ("tower_base", "sensor_head", "tower_b/sensor_head")."""
        parent = self.parent_tower(tower)
        if parent is None:
            return VEHICLE_PARENT
        return parent.frame_prefix + tower.mount.parent.split("/", 1)[1]

    def only_tower(self) -> TowerSpec:
        if len(self.towers) != 1:
            raise LayoutError(f"{TOWERS_FILE}: expected exactly one tower, found {len(self.towers)}.")
        return self.towers[0]

    def placed_cameras(self) -> tuple[str, ...]:
        """Every camera on some tower, in tower order, then each tower's order."""
        return tuple(name for tower in self.towers for name in tower.cameras)

    def tower_cameras(self, tower: TowerSpec) -> tuple[str, ...]:
        """The cameras `tower` carries, in camera-id order."""
        return tuple(sorted(tower.cameras, key=lambda name: self.cameras[name].camera_id))

    def legacy_documents(self, tower: TowerSpec | None = None) -> tuple[dict, dict]:
        """`(sensors, gimbal)` documents in the pre-layout shapes, for one tower.

        The existing acquisition, policy and geometry builders read these; the
        default layout reproduces the shipped single tower exactly.
        """
        tower = tower or self.only_tower()
        resolved = copy.deepcopy(dict(tower.resolved))
        sensors = resolved["sensors"]
        cameras = {}
        for name in self.tower_cameras(tower):
            section = {key: copy.deepcopy(value) for key, value in self.cameras[name].section.items()
                       if key != "id"}
            if name in tower.camera_mounts:
                section["mount"] = copy.deepcopy(dict(tower.camera_mounts[name]))
            cameras[name] = section
        sensors_doc = {
            "cameras": cameras,
            "imus": {"payload_imu": sensors["payload_imu"],
                     "vehicle_imu": copy.deepcopy(dict(self.vehicle_imu))},
            "lrf": {"lrf_range": sensors["lrf_range"]},
            "position_sensors": {"pan_position_sensor": sensors["pan_position_sensor"],
                                 "tilt_position_sensor": sensors["tilt_position_sensor"]},
        }
        gimbal = {"tower": {
            "vehicle_to_tower_base_translation_m": list(tower.mount.translation_m),
            "vehicle_to_tower_base_rotation_axis_angle": list(tower.mount.rotation_axis_angle),
            **resolved["structure"]}}
        gimbal.update({section: resolved[section] for section in _GIMBAL_SECTIONS})
        return sensors_doc, {"gimbal": gimbal}


def translate_legacy_paths(message: str, tower: TowerSpec) -> str:
    """Rewrite pre-layout file and key paths in a message into the layout's own.

    The acquisition, policy and geometry builders still read the shapes that
    `legacy_documents` rebuilds and name gimbal.yaml/sensors.yaml paths in their
    messages; this points the reader at the real key in towers.yaml instead.
    """
    kind = f"tower_types.{tower.type_name}"
    replacements = (
        ("gimbal.tower.vehicle_to_tower_base_translation_m", f"towers.{tower.name}.mount.translation_m"),
        ("gimbal.tower.vehicle_to_tower_base_rotation_axis_angle",
         f"towers.{tower.name}.mount.rotation_axis_angle"),
        ("gimbal.tower", f"{kind}.structure"),
        ("gimbal.yaml", "towers.yaml"),
        ("gimbal.", f"{kind}."),
        ("imus.payload_imu", f"{kind}.sensors.payload_imu"),
        ("lrf.lrf_range", f"{kind}.sensors.lrf_range"),
        ("position_sensors.", f"{kind}.sensors."),
        (f"{SENSORS_FILE}: {kind}", f"{TOWERS_FILE}: {kind}"),
    )
    for old, new in replacements:
        message = message.replace(old, new)
    if f"{TOWERS_FILE}: {kind}" in message and tower.resolved is not None:
        message += f" (the value may come from towers.{tower.name}.overrides)"
    return message


def _fail(source: str, path: str, message: str) -> LayoutError:
    return LayoutError(f"{source}: {path} {message}")


def _mapping(value: Any, source: str, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise _fail(source, path, f"must be a mapping, got {type(value).__name__}.")
    return value


def _vector(value: Any, size: int, source: str, path: str) -> tuple[float, ...]:
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(isinstance(item, bool) or not isinstance(item, (int, float))
                   or not math.isfinite(item) for item in value)):
        raise _fail(source, path, f"must be a list of {size} finite numbers, got {value!r}.")
    return tuple(float(item) for item in value)


def merge_overrides(base: Mapping[str, Any], overrides: Mapping[str, Any], path: str) -> dict:
    """Deep-merge `overrides` over a copy of `base`. Only keys that exist in the
    base are allowed; mappings merge, every other value (lists included) replaces."""
    merged = copy.deepcopy(dict(base))
    for key, value in overrides.items():
        where = f"{path}.{key}"
        if key not in base:
            raise _fail(TOWERS_FILE, where, f"is not a key of the tower type; known: {sorted(base)}.")
        if isinstance(base[key], Mapping):
            merged[key] = merge_overrides(base[key], _mapping(value, TOWERS_FILE, where), where)
        elif isinstance(value, Mapping):
            raise _fail(TOWERS_FILE, where, "replaces a value with a mapping.")
        else:
            merged[key] = copy.deepcopy(value)
    return merged


def _catalog(sensors: Mapping[str, Any]) -> dict[str, CameraSpec]:
    cameras = _mapping(sensors.get("cameras"), SENSORS_FILE, "cameras")
    if not cameras:
        raise _fail(SENSORS_FILE, "cameras", "must list at least one camera.")
    catalog: dict[str, CameraSpec] = {}
    used: dict[int, str] = {}
    for name, section in cameras.items():
        path = f"cameras.{name}"
        if not isinstance(name, str) or not _NAME.match(name):
            raise _fail(SENSORS_FILE, path, "is not a valid camera name (lowercase letters, digits, _).")
        section = _mapping(section, SENSORS_FILE, path)
        camera_id = section.get("id")
        if isinstance(camera_id, bool) or camera_id not in CAMERA_IDS:
            raise _fail(SENSORS_FILE, f"{path}.id", f"must be one of {list(CAMERA_IDS)}, got {camera_id!r}.")
        if camera_id in used:
            raise _fail(SENSORS_FILE, f"{path}.id", f"{camera_id} is already camera {used[camera_id]!r}'s id.")
        if name != f"cam{camera_id}":
            raise _fail(SENSORS_FILE, path, f"must be named 'cam{camera_id}' (camera id {camera_id}): the "
                        f"device, stream and wire camera id are tied to the name.")
        if section.get("fov_commandable") is True and camera_id not in COMMANDABLE_CAMERA_IDS:
            raise _fail(SENSORS_FILE, f"{path}.fov_commandable",
                        f"may be true only for cameras {list(COMMANDABLE_CAMERA_IDS)} (gimbal state "
                        f"reports only their active FOV); camera {camera_id} must keep a fixed FOV.")
        used[camera_id] = name
        catalog[name] = CameraSpec(name, camera_id, section)
    return catalog


def _mount(value: Any, path: str, earlier: Mapping[str, Mount]) -> Mount:
    """A tower's mount. `parent` is the vehicle or a frame of one of the `earlier`
    towers: `<tower>/tower_base` (fixed to the vehicle) or `<tower>/sensor_head`
    (rides its pan and tilt); translation and rotation are in that frame."""
    mount = _mapping(value, TOWERS_FILE, path)
    if set(mount) != _MOUNT_KEYS:
        raise _fail(TOWERS_FILE, path, f"must have exactly the keys {sorted(_MOUNT_KEYS)}, got {sorted(mount)}.")
    parent = mount["parent"]
    if parent != VEHICLE_PARENT:
        tower, _, frame = str(parent).partition("/")
        if tower not in earlier or frame not in STACK_FRAMES:
            raise _fail(TOWERS_FILE, f"{path}.parent",
                        f"is {parent!r}; it must be {VEHICLE_PARENT!r} or '<tower>/{BASE_MOUNT}' (fixed on that "
                        f"tower's base) or '<tower>/{HEAD_MOUNT}' (riding its pan and tilt) for a tower listed "
                        f"before this one {list(earlier)}.")
        if earlier[tower].rides:
            raise _fail(TOWERS_FILE, f"{path}.parent",
                        f"is {parent!r}, but tower {tower!r} rides another tower's sensor head; a riding "
                        f"tower cannot carry another tower.")
        if frame == HEAD_MOUNT and any(m.parent == parent for m in earlier.values()):
            raise _fail(TOWERS_FILE, f"{path}.parent", f"is {parent!r}, which already carries a tower.")
    translation = _vector(mount["translation_m"], 3, TOWERS_FILE, f"{path}.translation_m")
    rotation = _vector(mount["rotation_axis_angle"], 4, TOWERS_FILE, f"{path}.rotation_axis_angle")
    if math.hypot(*rotation[:3]) == 0.0:
        raise _fail(TOWERS_FILE, f"{path}.rotation_axis_angle", "needs a non-zero axis.")
    return Mount(parent, translation, rotation)


def _tower_type(name: str, value: Any) -> Mapping[str, Any]:
    path = f"tower_types.{name}"
    section = _mapping(value, TOWERS_FILE, path)
    if set(section) != _TYPE_KEYS:
        missing, extra = sorted(_TYPE_KEYS - set(section)), sorted(set(section) - _TYPE_KEYS)
        raise _fail(TOWERS_FILE, path, f"must have exactly the sections {sorted(_TYPE_KEYS)}"
                    f"{f'; missing {missing}' if missing else ''}{f'; unknown {extra}' if extra else ''}.")
    sensors = _mapping(section["sensors"], TOWERS_FILE, f"{path}.sensors")
    if set(sensors) != _TYPE_SENSORS:
        raise _fail(TOWERS_FILE, f"{path}.sensors",
                    f"must have exactly {sorted(_TYPE_SENSORS)}, got {sorted(sensors)}.")
    return section


def build_layout(towers_doc: Mapping[str, Any], sensors_doc: Mapping[str, Any]) -> VehicleLayout:
    """Validate parsed towers.yaml and sensors.yaml documents into a layout."""
    towers_doc = _mapping(towers_doc, TOWERS_FILE, "document")
    sensors_doc = _mapping(sensors_doc, SENSORS_FILE, "document")
    catalog = _catalog(sensors_doc)
    imus = _mapping(sensors_doc.get("imus"), SENSORS_FILE, "imus")
    vehicle_imu = _mapping(imus.get("vehicle_imu"), SENSORS_FILE, "imus.vehicle_imu")

    types = _mapping(towers_doc.get("tower_types"), TOWERS_FILE, "tower_types")
    if not types:
        raise _fail(TOWERS_FILE, "tower_types", "must define at least one tower type.")
    types = {name: _tower_type(name, section) for name, section in types.items()}
    entries = _mapping(towers_doc.get("towers"), TOWERS_FILE, "towers")
    if not entries:
        raise _fail(TOWERS_FILE, "towers", "must list at least one tower.")
    if len(entries) > MAX_TOWERS:
        raise _fail(TOWERS_FILE, "towers", f"lists {len(entries)} towers; at most {MAX_TOWERS} are "
                    f"supported (every tower carries at least one of the {MAX_CAMERAS} cameras).")

    towers: list[TowerSpec] = []
    carried: dict[str, str] = {}
    blocks: dict[int, str] = {}
    for index, (name, value) in enumerate(entries.items()):
        path = f"towers.{name}"
        if not isinstance(name, str) or not _NAME.match(name):
            raise _fail(TOWERS_FILE, path, "is not a valid tower name (lowercase letters, digits, _).")
        entry = _mapping(value, TOWERS_FILE, path)
        if not _REQUIRED_TOWER_KEYS <= set(entry) <= _TOWER_KEYS:
            raise _fail(TOWERS_FILE, path, f"must have the keys {sorted(_REQUIRED_TOWER_KEYS)} and may have "
                        f"'overrides'; got {sorted(entry)}.")
        type_name = entry["type"]
        if type_name not in types:
            raise _fail(TOWERS_FILE, f"{path}.type", f"{type_name!r} is not a tower type; known: {sorted(types)}.")
        mount = _mount(entry["mount"], f"{path}.mount", {tower.name: tower.mount for tower in towers})

        cameras = entry["cameras"]
        if (not isinstance(cameras, list) or not 1 <= len(cameras) <= MAX_CAMERAS
                or not all(isinstance(camera, str) for camera in cameras)):
            raise _fail(TOWERS_FILE, f"{path}.cameras",
                        f"must list one to {MAX_CAMERAS} camera names, got {cameras!r}.")
        for camera in cameras:
            if camera not in catalog:
                raise _fail(TOWERS_FILE, f"{path}.cameras",
                            f"names {camera!r}, which is not in the camera catalog {sorted(catalog)} "
                            f"({SENSORS_FILE}).")
            if camera in carried:
                raise _fail(TOWERS_FILE, f"{path}.cameras",
                            f"names {camera!r}, which tower {carried[camera]!r} already carries.")
            carried[camera] = name

        block = entry["port_block"]
        if isinstance(block, bool) or not isinstance(block, int) or block < 0:
            raise _fail(TOWERS_FILE, f"{path}.port_block", f"must be an integer >= 0, got {block!r}.")
        if index == 0 and block != 0:
            raise _fail(TOWERS_FILE, f"{path}.port_block", "must be 0 for the first tower.")
        if block in blocks:
            raise _fail(TOWERS_FILE, f"{path}.port_block", f"{block} is already tower {blocks[block]!r}'s block.")
        blocks[block] = name

        overrides = dict(_mapping(entry.get("overrides", {}) or {}, TOWERS_FILE, f"{path}.overrides"))
        camera_mounts = _mapping(overrides.pop("camera_mounts", {}) or {}, TOWERS_FILE,
                                 f"{path}.overrides.camera_mounts")
        for camera, mount_section in camera_mounts.items():
            where = f"{path}.overrides.camera_mounts.{camera}"
            if camera not in cameras:
                raise _fail(TOWERS_FILE, where, "overrides the mount of a camera this tower does not carry.")
            mount_section = _mapping(mount_section, TOWERS_FILE, where)
            if set(mount_section) != {"translation_m", "rotation_axis_angle"}:
                raise _fail(TOWERS_FILE, where, "must have exactly translation_m and rotation_axis_angle.")
            _vector(mount_section["translation_m"], 3, TOWERS_FILE, f"{where}.translation_m")
            _vector(mount_section["rotation_axis_angle"], 4, TOWERS_FILE, f"{where}.rotation_axis_angle")
        resolved = merge_overrides(types[type_name], overrides, f"{path}.overrides")
        prefix = "" if block == 0 else f"{name}/"
        towers.append(TowerSpec(name, type_name, mount, tuple(cameras), block, prefix, prefix,
                                resolved, {k: dict(v) for k, v in camera_mounts.items()}))

    if len(carried) > MAX_CAMERAS:
        raise _fail(TOWERS_FILE, "towers", f"carry {len(carried)} cameras; at most {MAX_CAMERAS} are supported.")
    return VehicleLayout(tuple(towers), catalog, vehicle_imu)
