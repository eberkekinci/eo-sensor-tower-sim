"""Placement preflight for layouts with more than one tower.

Two checks, from the same configuration the launcher writes into the world:

* **Swept volumes.** Each tower is modelled as vertical cylinders about its pan
  axis: the static base and mast, and what pan and tilt move (the pan body, and
  the tilt assembly with its sensor head, lens, cameras and LRF, over every tilt
  angle). Pan covers the full turn. Two towers whose cylinders overlap can run
  into each other. Webots does not collide the parts of one robot, so they
  would pass through each other and see each other's insides.
* **Home views.** Each camera's view cone at home (pan and tilt zero, the
  camera's widest FOV as a circular cone) must not hit another tower, also at
  home (boxes for its base, mast, pan body, tilt body and sensor head).

A single-tower layout has nothing to check.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Final, Mapping, Sequence

from eo_network.protocol import GeometryFrameValues
from eo_runtime import geometry as geo

#: Fixed in protos/EoSensorTower.proto, in the tilt frame: the tilt body's centre and
#: the lens tip's distance ahead of the sensor head's centre (Pose 0.0975 + half of 0.035).
TILT_BODY_OFFSET_M: Final = (0.05, 0.0, 0.0)
LENS_TIP_AHEAD_OF_HEAD_M: Final = 0.115
#: Pan body visual: centred this far above the pan anchor (PAN_BODY_VISUAL).
PAN_BODY_LIFT_M: Final = 0.025
#: Mast visual centre above the base origin (MAST_VISUAL).
MAST_CENTRE_M: Final = 0.165
#: Added to every reach for the small head-mounted parts (camera bodies, LRF).
MARGIN_M: Final = 0.02
_SAMPLE_STEP_M: Final = 0.002
_VERTICAL: Final = 1.0 - 1e-9


@dataclass(frozen=True)
class Part:
    """One tower part in the vehicle frame: a vertical cylinder about (x, y) of
    `radius` (what pan sweeps), or a box (`half_x`, `half_y` about (x, y), turned
    by `yaw`) for the static base and mast; both span z_min..z_max."""

    part: str
    x: float
    y: float
    z_min: float
    z_max: float
    radius: float = 0.0
    half_x: float = 0.0
    half_y: float = 0.0
    yaw: float = 0.0

    @property
    def is_box(self) -> bool:
        return self.half_x > 0.0

    def meets_in_z(self, other: "Part") -> bool:
        return self.z_min < other.z_max and other.z_min < self.z_max

    def _local(self, x: float, y: float) -> tuple[float, float]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy

    def distance_to_point(self, x: float, y: float) -> float:
        """Horizontal distance from (x, y) to this part (negative or zero inside)."""
        if not self.is_box:
            return math.hypot(x - self.x, y - self.y) - self.radius
        lx, ly = self._local(x, y)
        ox, oy = abs(lx) - self.half_x, abs(ly) - self.half_y
        return math.hypot(max(ox, 0.0), max(oy, 0.0)) + min(max(ox, oy), 0.0)

    def corners(self) -> list[tuple[float, float]]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x + c * u - s * v, self.y + s * u + c * v)
                for u, v in ((self.half_x, self.half_y), (-self.half_x, self.half_y),
                             (-self.half_x, -self.half_y), (self.half_x, -self.half_y))]

    def gap(self, other: "Part") -> float:
        """Horizontal clearance to `other`: negative when they overlap. Exact for
        circles and circle-box pairs; a separating-axis bound for two boxes."""
        if not self.is_box:
            return other.distance_to_point(self.x, self.y) - self.radius
        if not other.is_box:
            return other.gap(self)
        separation = -math.inf
        for box in (self, other):
            for angle in (box.yaw, box.yaw + math.pi / 2):
                axis = (math.cos(angle), math.sin(angle))
                spans = [[a[0] * axis[0] + a[1] * axis[1] for a in b.corners()] for b in (self, other)]
                separation = max(separation, max(min(spans[1]) - max(spans[0]),
                                                 min(spans[0]) - max(spans[1])))
        return separation


def _half_diagonal(size: Sequence[float], axes: int = 3) -> float:
    return math.sqrt(sum((value / 2.0) ** 2 for value in size[:axes]))


def _poses(frames: Sequence[GeometryFrameValues]) -> dict[str, tuple]:
    """Every frame's pose in the vehicle frame with the joints at zero (home)."""
    by_name = {frame.name: frame for frame in frames}
    poses: dict[str, tuple] = {"vehicle": ((0.0, 0.0, 0.0), geo.IDENTITY)}

    def pose(name: str) -> tuple:
        if name not in poses:
            frame = by_name[name]
            poses[name] = geo.compose(pose(frame.parent), (frame.translation_m, frame.rotation_xyzw))
        return poses[name]
    for name in by_name:
        pose(name)
    return poses


def _norm(vector: Sequence[float]) -> float:
    return math.sqrt(sum(value * value for value in vector))


def tower_parts(layout, tower, frames: Sequence[GeometryFrameValues]) -> list[Part]:
    """`tower`'s static parts (boxes) and swept parts (cylinders) in the vehicle frame.

    Raises ValueError for a tower whose pan axis is not vertical in the vehicle
    frame: the model assumes towers stand upright.
    """
    poses = _poses(frames)
    p = tower.frame_prefix
    structure = tower.resolved["structure"]
    base_t, base_q = poses[f"{p}tower_base"]
    pan_t, pan_q = poses[f"{p}pan"]
    tilt_t, _ = poses[f"{p}tilt"]
    axis = geo.rotate(pan_q, next(f for f in frames if f.name == f"{p}pan").joint_axis)
    if abs(axis[2]) < _VERTICAL:
        raise ValueError(f"tower {tower.name!r}: the placement check needs a vertical pan axis; "
                         f"config/towers.yaml towers.{tower.name}.mount tilts it to {axis}.")
    # Reach of everything tilt moves, from the tilt anchor, over every tilt angle.
    head = next(f for f in frames if f.name == f"{p}sensor_head").translation_m
    tilt_children = [f for f in frames if f.parent == f"{p}sensor_head"]
    reach = max(
        _norm(TILT_BODY_OFFSET_M) + _half_diagonal(structure["tilt_assembly"]["body_size_m"]),
        _norm(head) + _half_diagonal(structure["tilt_assembly"]["sensor_head_size_m"]),
        _norm(head) + LENS_TIP_AHEAD_OF_HEAD_M,
        *(_norm(tuple(a + b for a, b in zip(head, child.translation_m))) for child in tilt_children),
    ) + MARGIN_M
    # The tilt anchor's horizontal offset from the pan axis widens what pan sweeps.
    offset = math.hypot(tilt_t[0] - pan_t[0], tilt_t[1] - pan_t[1])
    base_size = structure["tower_base"]["size_m"]
    mast_size = structure["mast"]["size_m"]
    pan_size = structure["pan_body"]["size_m"]
    bz = base_t[2]
    forward = geo.rotate(base_q, (1.0, 0.0, 0.0))
    yaw = math.atan2(forward[1], forward[0])
    return [
        Part("base", base_t[0], base_t[1], bz - base_size[2] / 2, bz + base_size[2] / 2,
             half_x=base_size[0] / 2, half_y=base_size[1] / 2, yaw=yaw),
        Part("mast", base_t[0], base_t[1], bz + MAST_CENTRE_M - mast_size[2] / 2,
             bz + MAST_CENTRE_M + mast_size[2] / 2, half_x=mast_size[0] / 2, half_y=mast_size[1] / 2, yaw=yaw),
        Part("pan body", pan_t[0], pan_t[1], pan_t[2] + PAN_BODY_LIFT_M - pan_size[2] / 2,
             pan_t[2] + PAN_BODY_LIFT_M + pan_size[2] / 2, radius=_half_diagonal(pan_size, 2)),
        Part("tilt assembly", pan_t[0], pan_t[1], tilt_t[2] - reach, tilt_t[2] + reach, radius=offset + reach),
    ]


def home_parts(layout, tower, frames: Sequence[GeometryFrameValues]) -> list[Part]:
    """`tower` at home (pan and tilt zero) as boxes in the vehicle frame: base, mast,
    pan body, tilt body and sensor head (the lens and cameras sit in MARGIN_M)."""
    poses = _poses(frames)
    p = tower.frame_prefix
    structure = tower.resolved["structure"]
    base_t, base_q = poses[f"{p}tower_base"]
    forward = geo.rotate(base_q, (1.0, 0.0, 0.0))
    yaw = math.atan2(forward[1], forward[0])
    tilt_t, tilt_q = poses[f"{p}tilt"]
    pan_t, _ = poses[f"{p}pan"]

    def box(name, centre, size, grow=0.0):
        return Part(name, centre[0], centre[1], centre[2] - size[2] / 2 - grow, centre[2] + size[2] / 2 + grow,
                    half_x=size[0] / 2 + grow, half_y=size[1] / 2 + grow, yaw=yaw)
    static = tower_parts(layout, tower, frames)[:2]
    pan_body = (pan_t[0], pan_t[1], pan_t[2] + PAN_BODY_LIFT_M)
    tilt_body = tuple(a + b for a, b in zip(tilt_t, geo.rotate(tilt_q, TILT_BODY_OFFSET_M)))
    head = poses[f"{p}sensor_head"][0]
    return [*static,
            box("pan body", pan_body, structure["pan_body"]["size_m"]),
            box("tilt body", tilt_body, structure["tilt_assembly"]["body_size_m"]),
            box("sensor head", head, structure["tilt_assembly"]["sensor_head_size_m"], MARGIN_M)]


def _cone_hits(origin, direction, half_angle: float, parts: Sequence[Part]) -> Part | None:
    """The first part a circular view cone hits, sampled out past the farthest one."""
    tangent = math.tan(half_angle)
    farthest = max(math.hypot(p.x - origin[0], p.y - origin[1]) + max(p.radius, p.half_x + p.half_y)
                   + max(abs(p.z_min - origin[2]), abs(p.z_max - origin[2])) for p in parts)
    for step in range(1, int(farthest / _SAMPLE_STEP_M) + 2):
        t = step * _SAMPLE_STEP_M
        point = tuple(o + t * d for o, d in zip(origin, direction))
        spread = t * tangent
        for part in parts:
            if (part.distance_to_point(point[0], point[1]) < spread
                    and part.z_min - spread < point[2] < part.z_max + spread):
                return part
    return None


def placement_problems(root: Path) -> list[str]:
    """Why the configured towers' placement is unsafe; empty when it is fine."""
    layout = geo._layout(root)
    if len(layout.towers) < 2:
        return []
    frames = geo.load_tower_geometry(root).frames
    parts = {tower.name: tower_parts(layout, tower, frames) for tower in layout.towers}
    problems = []
    names = [tower.name for tower in layout.towers]
    for index, a in enumerate(names):
        for b in names[index + 1:]:
            for part_a in parts[a]:
                for part_b in parts[b]:
                    gap = part_a.gap(part_b)
                    if part_a.meets_in_z(part_b) and gap < 0:
                        problems.append(
                            f"towers {a!r} and {b!r} can run into each other: {a}'s {part_a.part} and "
                            f"{b}'s {part_b.part} overlap by {-gap:.3f} m (pan and tilt over their full "
                            f"range). Move them apart (config/towers.yaml towers.<name>.mount."
                            f"translation_m) or to different heights.")
    poses = _poses(frames)
    at_home = {tower.name: home_parts(layout, tower, frames) for tower in layout.towers}
    for tower in layout.towers:
        others = [(other, part) for other, items in at_home.items() if other != tower.name for part in items]
        for camera in tower.cameras:
            origin, rotation = poses[f"{tower.frame_prefix}{camera}"]
            direction = geo.rotate(rotation, (1.0, 0.0, 0.0))
            _, _, widest = geo._fov(layout.cameras[camera].section, camera)
            hit = _cone_hits(origin, direction, widest / 2.0, [part for _, part in others])
            if hit is not None:
                owner = next(other for other, part in others if part is hit)
                problems.append(
                    f"{camera} on tower {tower.name!r} sees tower {owner!r}'s {hit.part} at home "
                    f"({math.degrees(widest):.1f} deg widest FOV). Move the towers so no camera "
                    f"looks across another tower at pan and tilt zero.")
    return problems


def check_placement(root: Path) -> None:
    """Refuse an unsafe placement (preflight)."""
    problems = placement_problems(root)
    if problems:
        raise ValueError("Tower placement: " + " ".join(problems))
