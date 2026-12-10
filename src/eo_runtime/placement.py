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
#: A stacked tower's bracket (a launcher-drawn visual): square post and arm section.
BRACKET_SECTION_M: Final = 0.04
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


_poses = geo.home_poses


def _norm(vector: Sequence[float]) -> float:
    return math.sqrt(sum(value * value for value in vector))


def _tilt_reach(tower, frames: Sequence[GeometryFrameValues]) -> float:
    """Reach of everything `tower`'s tilt moves, from the tilt anchor, over every tilt
    angle (a tower riding this head is checked on its own, see riding_problems)."""
    p = tower.frame_prefix
    structure = tower.resolved["structure"]
    head = next(f for f in frames if f.name == f"{p}sensor_head").translation_m
    tilt_children = [f for f in frames if f.parent == f"{p}sensor_head" and not f.name.endswith("tower_base")]
    return max(
        _norm(TILT_BODY_OFFSET_M) + _half_diagonal(structure["tilt_assembly"]["body_size_m"]),
        _norm(head) + _half_diagonal(structure["tilt_assembly"]["sensor_head_size_m"]),
        _norm(head) + LENS_TIP_AHEAD_OF_HEAD_M,
        *(_norm(tuple(a + b for a, b in zip(head, child.translation_m))) for child in tilt_children),
    ) + MARGIN_M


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
    reach = _tilt_reach(tower, frames)
    # The tilt anchor's horizontal offset from the pan axis widens what pan sweeps.
    offset = math.hypot(tilt_t[0] - pan_t[0], tilt_t[1] - pan_t[1])
    base_size = structure["tower_base"]["size_m"]
    mast_size = structure["mast"]["size_m"]
    pan_size = structure["pan_body"]["size_m"]
    bz = base_t[2]
    forward = geo.rotate(base_q, (1.0, 0.0, 0.0))
    yaw = math.atan2(forward[1], forward[0])
    return [*_structure_parts(base_t, yaw, bz, base_size, mast_size, pan_t, tilt_t, pan_size, reach, offset),
            *bracket_parts(layout, tower, frames)]


def _structure_parts(base_t, yaw, bz, base_size, mast_size, pan_t, tilt_t, pan_size, reach, offset) -> list[Part]:
    return [
        Part("base", base_t[0], base_t[1], bz - base_size[2] / 2, bz + base_size[2] / 2,
             half_x=base_size[0] / 2, half_y=base_size[1] / 2, yaw=yaw),
        Part("mast", base_t[0], base_t[1], bz + MAST_CENTRE_M - mast_size[2] / 2,
             bz + MAST_CENTRE_M + mast_size[2] / 2, half_x=mast_size[0] / 2, half_y=mast_size[1] / 2, yaw=yaw),
        Part("pan body", pan_t[0], pan_t[1], pan_t[2] + PAN_BODY_LIFT_M - pan_size[2] / 2,
             pan_t[2] + PAN_BODY_LIFT_M + pan_size[2] / 2, radius=_half_diagonal(pan_size, 2)),
        Part("tilt assembly", pan_t[0], pan_t[1], tilt_t[2] - reach, tilt_t[2] + reach, radius=offset + reach),
    ]


def bracket_parts(layout, tower, frames: Sequence[GeometryFrameValues]) -> list[Part]:
    """A stacked tower's bracket in the vehicle frame: a post standing at the parent
    tower's base level, behind the parent's pan axis and clear of everything its pan
    and tilt sweep, and an arm under the stacked tower's base reaching back to the
    post. Empty for a tower on the vehicle. The launcher draws these boxes."""
    parent = layout.parent_tower(tower)
    if parent is None or tower.mount.rides:
        return []
    poses = _poses(frames)
    parent_t, parent_q = poses[f"{parent.frame_prefix}tower_base"]
    base_t, _ = poses[f"{tower.frame_prefix}tower_base"]
    sweep = tower_parts(layout, parent, frames)[3]
    half = BRACKET_SECTION_M / 2
    back = geo.rotate(parent_q, (-1.0, 0.0, 0.0))
    distance = sweep.radius + MARGIN_M + half
    post_x, post_y = sweep.x + back[0] * distance, sweep.y + back[1] * distance
    floor = parent_t[2] - parent.resolved["structure"]["tower_base"]["size_m"][2] / 2
    top = base_t[2] - tower.resolved["structure"]["tower_base"]["size_m"][2] / 2
    dx, dy = base_t[0] - post_x, base_t[1] - post_y
    length = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)
    return [
        Part("bracket post", post_x, post_y, floor, top - BRACKET_SECTION_M, half_x=half, half_y=half, yaw=yaw),
        Part("bracket arm", post_x + dx / 2, post_y + dy / 2, top - BRACKET_SECTION_M, top,
             half_x=length / 2 + half, half_y=half, yaw=yaw),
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
    static = tower_parts(layout, tower, frames)[:2] + bracket_parts(layout, tower, frames)
    pan_body = (pan_t[0], pan_t[1], pan_t[2] + PAN_BODY_LIFT_M)
    tilt_body = tuple(a + b for a, b in zip(tilt_t, geo.rotate(tilt_q, TILT_BODY_OFFSET_M)))
    head = poses[f"{p}sensor_head"][0]
    return [*static,
            box("pan body", pan_body, structure["pan_body"]["size_m"]),
            box("tilt body", tilt_body, structure["tilt_assembly"]["body_size_m"]),
            box("sensor head", head, structure["tilt_assembly"]["sensor_head_size_m"], MARGIN_M)]


# ------------------------------------------------------------ riding towers
#: Lower tilt angles are sampled this finely when a riding tower is checked.
_TILT_SAMPLE_DEG: Final = 1.0
_BOX_SAMPLE_M: Final = 0.02
#: The spacer under a riding tower's base (a launcher-drawn visual), square section.
SPACER_SECTION_M: Final = 0.04


def _inverse_apply(pose: tuple, point: Sequence[float]) -> tuple[float, float, float]:
    t, q = pose
    return geo.rotate(geo.quaternion_conjugate(q), tuple(a - b for a, b in zip(point, t)))


def _box_spheres(origin, rotation, centre, size) -> list[tuple[tuple, float]]:
    """A box (centre and size in the frame at origin/rotation) as small spheres that
    cover it: a grid no coarser than _BOX_SAMPLE_M along each side."""
    counts = [max(1, int(math.ceil(side / _BOX_SAMPLE_M))) for side in size]
    cell = [side / count for side, count in zip(size, counts)]
    radius = _half_diagonal(cell)
    spheres = []
    for i in range(counts[0]):
        for j in range(counts[1]):
            for k in range(counts[2]):
                local = tuple(c - s / 2 + w * (n + 0.5) for c, s, w, n in zip(centre, size, cell, (i, j, k)))
                spheres.append((tuple(o + v for o, v in zip(origin, geo.rotate(rotation, local))), radius))
    return spheres


def spacer_box(layout, rider, frames: Sequence[GeometryFrameValues]) -> tuple[tuple, tuple] | None:
    """The spacer the launcher draws between a riding tower's base and its parent's
    sensor head, as (centre, size) in the head frame: under the base, at the point
    of the head nearest the base centre. None when the base sits on the head, does
    not overlap it or is not upright on it."""
    if not rider.mount.rides:
        return None
    parent = layout.parent_tower(rider)
    head_size = parent.resolved["structure"]["tilt_assembly"]["sensor_head_size_m"]
    base = next(f for f in frames if f.name == f"{rider.frame_prefix}tower_base")
    x, y, z = base.translation_m
    if geo.rotate(base.rotation_xyzw, (0.0, 0.0, 1.0))[2] < _VERTICAL:
        return None
    base_size = rider.resolved["structure"]["tower_base"]["size_m"]
    half = SPACER_SECTION_M / 2
    sx = min(max(x, -head_size[0] / 2 + half), head_size[0] / 2 - half)
    sy = min(max(y, -head_size[1] / 2 + half), head_size[1] / 2 - half)
    local = geo.rotate(geo.quaternion_conjugate(base.rotation_xyzw), (sx - x, sy - y, 0.0))
    if abs(local[0]) > base_size[0] / 2 - half or abs(local[1]) > base_size[1] / 2 - half:
        return None
    top = head_size[2] / 2
    gap = z - base_size[2] / 2 - top
    if gap <= 1e-9:
        return None
    return (sx, sy, top + gap / 2), (SPACER_SECTION_M, SPACER_SECTION_M, gap)


def _rider_spheres(layout, rider, frames: Sequence[GeometryFrameValues]) -> list[tuple[str, tuple, float, bool]]:
    """The riding tower as spheres in its parent's tilt frame: (part, centre, radius,
    moving). Moving parts (pan body, the tilt sweep) turn with the rider's own joints;
    base and mast are fixed to the parent's head."""
    parent = layout.parent_tower(rider)
    poses = _poses(frames)
    tilt_pose = poses[f"{parent.frame_prefix}tilt"]
    p = rider.frame_prefix
    structure = rider.resolved["structure"]
    base_t, base_q = poses[f"{p}tower_base"]
    pan_t, _ = poses[f"{p}pan"]
    tilt_t, _ = poses[f"{p}tilt"]
    local = lambda point: _inverse_apply(tilt_pose, point)  # noqa: E731
    up = geo.rotate(base_q, (0.0, 0.0, 1.0))
    spheres = [(name, local(point), radius, False)
               for name, centre, size in (("base", (0.0, 0.0, 0.0), structure["tower_base"]["size_m"]),
                                          ("mast", (0.0, 0.0, MAST_CENTRE_M), structure["mast"]["size_m"]))
               for point, radius in _box_spheres(base_t, base_q, centre, size)]
    # The spacer (spacer_box) needs no spheres: it stands on the head's top face
    # inside its footprint, so at every parent tilt each of its points is farther
    # from the parent's pan body than the head's top face below it.
    pan_body = tuple(a + u * PAN_BODY_LIFT_M for a, u in zip(pan_t, up))
    spheres.append(("pan body", local(pan_body), _half_diagonal(structure["pan_body"]["size_m"]), True))
    # The tilt sweep about the rider's pan axis at the tilt anchor's height.
    rise = sum((a - b) * u for a, b, u in zip(tilt_t, pan_t, up))
    centre = tuple(a + u * rise for a, u in zip(pan_t, up))
    offset = _norm(tuple(a - b for a, b in zip(tilt_t, centre)))
    spheres.append(("tilt assembly", local(centre), _tilt_reach(rider, frames) + offset, True))
    return spheres


def _tilt_angles(tower) -> list[float]:
    limits = tower.resolved["limits"]["tilt"]
    low, high = float(limits["min_deg"]), float(limits["max_deg"])
    count = max(1, int(math.ceil((high - low) / _TILT_SAMPLE_DEG)))
    return [math.radians(low + (high - low) * i / count) for i in range(count + 1)]


def _in_pan_frame(parent, frames, angle: float, point: Sequence[float]) -> tuple[float, float, float]:
    """A point of the parent's tilt frame in its pan frame, with tilt at `angle`."""
    tilt = next(f for f in frames if f.name == f"{parent.frame_prefix}tilt")
    turned = geo.compose(((0.0, 0.0, 0.0), tilt.rotation_xyzw),
                         ((0.0, 0.0, 0.0), geo.quaternion_from_axis_angle(tilt.joint_axis, angle)))[1]
    return tuple(a + b for a, b in zip(tilt.translation_m, geo.rotate(turned, point)))


def _cylinder_distance(point: Sequence[float], radius: float, z_min: float, z_max: float) -> float:
    """Distance from a point to a solid vertical cylinder about the frame's z axis."""
    dx = max(math.hypot(point[0], point[1]) - radius, 0.0)
    dz = max(z_min - point[2], point[2] - z_max, 0.0)
    return math.hypot(dx, dz)


def _box_distance(point: Sequence[float], low: Sequence[float], high: Sequence[float]) -> float:
    return math.sqrt(sum(max(lo - x, 0.0, x - hi) ** 2 for x, lo, hi in zip(point, low, high)))


def riding_problems(layout, rider, frames: Sequence[GeometryFrameValues]) -> list[str]:
    """Why a tower riding another's sensor head can hit its parent: its parts against
    the parent's base, mast and pan body over the parent's whole tilt range (pan
    turns them together), and its moving parts against the parent's tilt body and
    sensor head (with cameras and lens)."""
    parent = layout.parent_tower(rider)
    poses = _poses(frames)
    p = parent.frame_prefix
    structure = parent.resolved["structure"]
    pan_t, _ = poses[f"{p}pan"]
    base_t, _ = poses[f"{p}tower_base"]
    base_size, mast_size = structure["tower_base"]["size_m"], structure["mast"]["size_m"]
    pan_size = structure["pan_body"]["size_m"]
    off = math.hypot(base_t[0] - pan_t[0], base_t[1] - pan_t[1])
    bz = base_t[2] - pan_t[2]
    # Base and mast turn under the pan frame (cylinders about the pan axis); the pan
    # body turns with it and with the rider, so it is a fixed box in that frame.
    static = [
        ("base", off + _half_diagonal(base_size, 2), bz - base_size[2] / 2, bz + base_size[2] / 2),
        ("mast", off + _half_diagonal(mast_size, 2), bz + MAST_CENTRE_M - mast_size[2] / 2,
         bz + MAST_CENTRE_M + mast_size[2] / 2),
    ]
    pan_low = (-pan_size[0] / 2, -pan_size[1] / 2, PAN_BODY_LIFT_M - pan_size[2] / 2)
    pan_high = (pan_size[0] / 2, pan_size[1] / 2, PAN_BODY_LIFT_M + pan_size[2] / 2)
    spheres = _rider_spheres(layout, rider, frames)
    problems: dict[tuple[str, str], float] = {}
    for angle in _tilt_angles(parent):
        for part, centre, radius, _ in spheres:
            point = _in_pan_frame(parent, frames, angle, centre)
            gaps = [(name, _cylinder_distance(point, cylinder, z_min, z_max)) for name, cylinder, z_min, z_max in static]
            gaps.append(("pan body", _box_distance(point, pan_low, pan_high)))
            for name, gap in gaps:
                overlap = radius - gap
                if overlap > 0:
                    key = (part, name)
                    problems[key] = max(problems.get(key, 0.0), overlap)
    head = next(f for f in frames if f.name == f"{p}sensor_head").translation_m
    head_size, body_size = structure["tilt_assembly"]["sensor_head_size_m"], structure["tilt_assembly"]["body_size_m"]
    boxes = [
        ("sensor head", (head[0] - head_size[0] / 2 - MARGIN_M, head[1] - head_size[1] / 2 - MARGIN_M,
                         head[2] - head_size[2] / 2 - MARGIN_M),
         (head[0] + max(head_size[0] / 2, LENS_TIP_AHEAD_OF_HEAD_M) + MARGIN_M, head[1] + head_size[1] / 2 + MARGIN_M,
          head[2] + head_size[2] / 2 + MARGIN_M)),
        ("tilt body", tuple(c - s / 2 for c, s in zip(TILT_BODY_OFFSET_M, body_size)),
         tuple(c + s / 2 for c, s in zip(TILT_BODY_OFFSET_M, body_size))),
    ]
    for part, centre, radius, moving in spheres:
        if not moving:
            continue        # base and mast are the mount itself
        for name, low, high in boxes:
            overlap = radius - _box_distance(centre, low, high)
            if overlap > 0:
                key = (part, name)
                problems[key] = max(problems.get(key, 0.0), overlap)
    return [f"tower {rider.name!r} riding {parent.name!r}'s sensor head can hit it: {rider.name}'s {part} and "
            f"{parent.name}'s {name} overlap by {overlap:.3f} m (over {parent.name}'s tilt range and "
            f"{rider.name}'s own pan and tilt). Move it (config/towers.yaml towers.{rider.name}.mount."
            f"translation_m, in {parent.name}'s sensor-head frame)."
            for (part, name), overlap in problems.items()]


def riding_envelope(layout, rider, frames: Sequence[GeometryFrameValues]) -> Part:
    """Everything a riding tower can reach as its parent pans and tilts: a vertical
    cylinder about the parent's pan axis in the vehicle frame (for other towers)."""
    parent = layout.parent_tower(rider)
    pan_t, _ = _poses(frames)[f"{parent.frame_prefix}pan"]
    radius, z_min, z_max = 0.0, math.inf, -math.inf
    for angle in _tilt_angles(parent):
        for _, centre, size, _ in _rider_spheres(layout, rider, frames):
            point = _in_pan_frame(parent, frames, angle, centre)
            radius = max(radius, math.hypot(point[0], point[1]) + size)
            z_min, z_max = min(z_min, point[2] - size), max(z_max, point[2] + size)
    return Part("riding envelope", pan_t[0], pan_t[1], pan_t[2] + z_min, pan_t[2] + z_max, radius=radius)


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
    parts = {tower.name: ([riding_envelope(layout, tower, frames)] if tower.mount.rides
                          else tower_parts(layout, tower, frames)) for tower in layout.towers}
    problems = []
    for tower in layout.towers:
        if tower.mount.rides:
            problems += riding_problems(layout, tower, frames)
    carried = {(tower.mount.parent_tower, tower.name) for tower in layout.towers if tower.mount.rides}
    names = [tower.name for tower in layout.towers]
    for index, a in enumerate(names):
        for b in names[index + 1:]:
            if (a, b) in carried:
                continue    # checked by riding_problems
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
