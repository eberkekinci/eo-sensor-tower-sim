"""Truth target extents: each target's size, read from its own geometry.

With truth on, the scene Supervisor writes `truth_targets.json` next to
`ground_truth.csv` once at startup. For every truth target (fleet members, the
recorded SUMO slots and pedestrians) it walks the target node's tree through the
Supervisor API (`getBaseNodeField` reaches PROTO internals) and unions the
`boundingObject` geometry of every Solid in it: Box, Cylinder, Capsule, Sphere
and IndexedFaceSet, nested in Pose, Transform, Group, Shape, Solid children and
joint end points. The result is an axis-aligned box in the target node's own
frame, the frame whose position and orientation ground_truth.csv records.

The same walk also unions the visual Shape geometry. Primitive and
IndexedFaceSet geometry (including procedural PROTO geometry whose base node is
an IndexedFaceSet, like the stock Pedestrian's body parts) is readable; Mesh
geometry is a file the Supervisor cannot inspect. The recorded box is the
collision box when the model has collision shapes (the authored envelope; visual
helper geometry such as the stock cars' light and indicator meshes can lie far
outside the body), otherwise the visual box when every visual part was readable
(the stock Pedestrian, whose collision shapes are off by default), otherwise a
partial visual box; `source` says which, and `visual` / `collision` give each
walk's parts.

The tracking analyser uses the box centre as the target's geometric centre and
its size for the association gate (eo_debug.analysis). Field meanings:
docs/reference/tracking-debug.md#truth_targetsjson.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any, Iterable, Sequence

SCHEMA_VERSION = 1
FILE_NAME = "truth_targets.json"

#: Truth pose recorded per target class (ground_truth.csv columns).
POSE_YAW_PITCH_BANK = "position_yaw_pitch_bank"   # <id>_x/y/z_m, yaw, pitch, bank: R = Rz Ry Rx
POSE_YAW = "position_yaw"                         # <id>_x/y/z_m, yaw only (level)

Matrix = tuple[tuple[float, float, float], ...]
IDENTITY: Matrix = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

_TRANSFORM_TYPES = {"Pose", "Transform", "Solid", "Robot"}
_GROUP_TYPES = {"Group"}
#: Fields that hold child nodes, by kind (MF = list, SF = single node).
_CHILD_FIELDS = (("children", "MF"), ("endPoint", "SF"), ("fastHelix", "SF"), ("slowHelix", "SF"))


def rotation_matrix(axis_angle: Sequence[float]) -> Matrix:
    """Webots SFRotation [x, y, z, angle] as a row-major 3x3 matrix."""
    x, y, z, angle = (float(v) for v in axis_angle)
    norm = math.sqrt(x*x + y*y + z*z)
    if norm < 1e-12 or angle == 0.0:
        return IDENTITY
    x, y, z = x/norm, y/norm, z/norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return ((t*x*x + c, t*x*y - s*z, t*x*z + s*y),
            (t*x*y + s*z, t*y*y + c, t*y*z - s*x),
            (t*x*z - s*y, t*y*z + s*x, t*z*z + c))


def _mul(a: Matrix, b: Matrix) -> Matrix:
    return tuple(tuple(sum(a[r][k]*b[k][c] for k in range(3)) for c in range(3)) for r in range(3))


def _apply(rotation: Matrix, translation: Sequence[float], point: Sequence[float]):
    return tuple(translation[r] + sum(rotation[r][k]*point[k] for k in range(3)) for r in range(3))


class _Walk:
    """Accumulates the bounding box of collision shapes in the root node's frame."""

    def __init__(self) -> None:
        self.lo = [math.inf]*3
        self.hi = [-math.inf]*3
        self.parts: dict[str, int] = {}
        self.unreadable: dict[str, int] = {}

    def add(self, rotation: Matrix, translation, corners: Iterable[Sequence[float]], kind: str):
        for corner in corners:
            point = _apply(rotation, translation, corner)
            for i in range(3):
                self.lo[i] = min(self.lo[i], point[i])
                self.hi[i] = max(self.hi[i], point[i])
        self.parts[kind] = self.parts.get(kind, 0) + 1

    def skip(self, kind: str) -> None:
        self.unreadable[kind] = self.unreadable.get(kind, 0) + 1


def _field(node: Any, name: str):
    """A field of a plain node, or of a PROTO's base node (its internals).

    getBaseNodeField only on PROTO nodes: Webots prints an error for each call
    on a plain node.
    """
    if node.isProto():
        field = node.getBaseNodeField(name)
        return field if field is not None else node.getField(name)
    return node.getField(name)


def _type(node: Any) -> str:
    base = getattr(node, "getBaseTypeName", None)
    return base() if base is not None else node.getTypeName()


def _local(node: Any, kind: str) -> tuple[Matrix, tuple[float, float, float]]:
    if kind not in _TRANSFORM_TYPES:
        return IDENTITY, (0.0, 0.0, 0.0)
    translation = _field(node, "translation")
    rotation = _field(node, "rotation")
    t = tuple(translation.getSFVec3f()) if translation is not None else (0.0, 0.0, 0.0)
    r = rotation_matrix(rotation.getSFRotation()) if rotation is not None else IDENTITY
    scale = _field(node, "scale") if kind == "Transform" else None
    if scale is not None:
        sx, sy, sz = scale.getSFVec3f()
        r = tuple((row[0]*sx, row[1]*sy, row[2]*sz) for row in r)
    return r, t


def _compose(parent: tuple[Matrix, Sequence[float]], child: tuple[Matrix, Sequence[float]]):
    (pr, pt), (cr, ct) = parent, child
    return _mul(pr, cr), _apply(pr, pt, ct)


def _box(hx: float, hy: float, hz: float):
    return [(sx*hx, sy*hy, sz*hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]


def _geometry(walk: _Walk, node: Any, pose) -> None:
    """A boundingObject subtree."""
    if node is None:
        return
    kind = _type(node)
    if kind in _TRANSFORM_TYPES or kind in _GROUP_TYPES:
        pose = _compose(pose, _local(node, kind))
        children = _field(node, "children")
        for index in range(children.getCount() if children is not None else 0):
            _geometry(walk, children.getMFNode(index), pose)
        return
    if kind == "Shape":
        geometry = _field(node, "geometry")
        _geometry(walk, geometry.getSFNode() if geometry is not None else None, pose)
        return
    rotation, translation = pose
    if kind == "Box":
        sx, sy, sz = _field(node, "size").getSFVec3f()
        walk.add(rotation, translation, _box(sx/2, sy/2, sz/2), kind)
    elif kind == "Cylinder":
        r, h = _field(node, "radius").getSFFloat(), _field(node, "height").getSFFloat()
        walk.add(rotation, translation, _box(r, r, h/2), kind)
    elif kind == "Capsule":
        r, h = _field(node, "radius").getSFFloat(), _field(node, "height").getSFFloat()
        walk.add(rotation, translation, _box(r, r, h/2 + r), kind)
    elif kind == "Sphere":
        r = _field(node, "radius").getSFFloat()
        walk.add(rotation, translation, _box(r, r, r), kind)
    elif kind == "IndexedFaceSet":
        coord = _field(node, "coord")
        point_node = coord.getSFNode() if coord is not None else None
        points = _field(point_node, "point") if point_node is not None else None
        count = points.getCount() if points is not None else 0
        if count:
            walk.add(rotation, translation, [points.getMFVec3f(i) for i in range(count)], kind)
        else:
            walk.skip(kind)
    else:
        walk.skip(kind)


def _solid_tree(collision: _Walk, visual: _Walk, node: Any, pose, *, root: bool) -> None:
    """A node of the target's scene tree: transforms, Solids, joints, propellers, Shapes."""
    if node is None:
        return
    kind = _type(node)
    if kind == "Shape":
        geometry = _field(node, "geometry")
        _geometry(visual, geometry.getSFNode() if geometry is not None else None, pose)
        return
    if not root:
        pose = _compose(pose, _local(node, kind))
    bounding = _field(node, "boundingObject") if kind in ("Solid", "Robot") else None
    if bounding is not None:
        _geometry(collision, bounding.getSFNode(), pose)
    for name, multiplicity in _CHILD_FIELDS:
        field = _field(node, name)
        if field is None:
            continue
        if multiplicity == "MF":
            for index in range(field.getCount()):
                _solid_tree(collision, visual, field.getMFNode(index), pose, root=False)
        else:
            _solid_tree(collision, visual, field.getSFNode(), pose, root=False)


def _summary(walk: _Walk) -> dict[str, Any]:
    found = all(math.isfinite(v) for v in (*walk.lo, *walk.hi))
    return {"bounds_min_m": [round(v, 6) for v in walk.lo] if found else None,
            "bounds_max_m": [round(v, 6) for v in walk.hi] if found else None,
            "parts": dict(sorted(walk.parts.items())),
            "unreadable": dict(sorted(walk.unreadable.items()))}


def choose_box(walks: dict[str, Any]) -> tuple[str | None, Any, Any]:
    """(source, bounds_min_m, bounds_max_m) from the visual and collision walks."""
    collision, visual = walks.get("collision") or {}, walks.get("visual") or {}
    if collision.get("bounds_min_m") is not None:
        return "collision", collision["bounds_min_m"], collision["bounds_max_m"]
    if visual.get("bounds_min_m") is not None:
        source = "visual" if not visual.get("unreadable") else "visual_partial"
        return source, visual["bounds_min_m"], visual["bounds_max_m"]
    return None, None, None


def node_extent(node: Any) -> dict[str, Any]:
    """Box of `node`'s collision or visual geometry, in its own frame (see module doc)."""
    collision, visual = _Walk(), _Walk()
    _solid_tree(collision, visual, node, (IDENTITY, (0.0, 0.0, 0.0)), root=True)
    walks = {"visual": _summary(visual), "collision": _summary(collision)}
    source, lo, hi = choose_box(walks)
    return {"type": node.getTypeName(), "source": source, "bounds_min_m": lo, "bounds_max_m": hi,
            **walks}


def target_record(target_id: str, target_class: str, pose: str, node: Any) -> dict[str, Any]:
    return {"id": target_id, "class": target_class, "pose": pose, **node_extent(node)}


def write_truth_targets(path: Path, targets: Sequence[dict[str, Any]], *,
                        untracked: Sequence[str] = ()) -> None:
    """Write truth_targets.json atomically (once, at scene startup)."""
    document = {"schema_version": SCHEMA_VERSION, "frame": "target node",
                "targets": list(targets),
                "untracked_targets": list(untracked)}
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, path)
