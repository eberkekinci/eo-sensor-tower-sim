"""Truth geometry: poses, camera frames, true bearings and line-of-sight rates.

Conventions (EOM2, docs/reference/frames-and-units.md): camera axes are FLU with
the boresight +X, image right -Y and image down -Z. A bearing is
`ax = atan2(-y, x)`, `ay = atan2(-z, x)` of the target direction in camera axes;
a point is behind the camera when x <= 0.

Timing: ground_truth.csv row r holds simulation time r * step. A camera frame
captured at step k shows each target's pose from row k + (that target class's
row offset) and the vehicle and sensor-head poses from row k + TRUTH_POSE_ROW_OFFSET_STEPS
(eo_debug; measured, docs/reference/tracking-debug.md#truth-timing-rule).
"""
from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

import numpy as np

from eo_acquisition import device_table as dt

from eo_debug import (SUMO_HIDDEN_TOLERANCE_M, SUMO_HIDDEN_X_M, TRUTH_MAX_SPEED_M_S_BY_CLASS,
                      TRUTH_POSE_ROW_OFFSET_STEPS, truth_target_row_offset)
from eo_debug.target_extent import FILE_NAME as TARGETS_FILE, POSE_YAW, POSE_YAW_PITCH_BANK, choose_box


# ------------------------------------------------------------------ rotations
def quaternion_matrix(q: Sequence[float]) -> np.ndarray:
    """Unit quaternion (x, y, z, w) as a 3x3 rotation matrix."""
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])


def axis_angle_matrix(axis: Sequence[float], angle: np.ndarray) -> np.ndarray:
    """Rotation(s) about a fixed unit axis; `angle` may be an array (n,) -> (n, 3, 3)."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    angle = np.asarray(angle, float)
    c, s = np.cos(angle), np.sin(angle)
    t = 1 - c
    x, y, z = a
    m = np.empty(angle.shape + (3, 3))
    m[..., 0, 0] = t*x*x + c; m[..., 0, 1] = t*x*y - s*z; m[..., 0, 2] = t*x*z + s*y
    m[..., 1, 0] = t*x*y + s*z; m[..., 1, 1] = t*y*y + c; m[..., 1, 2] = t*y*z - s*x
    m[..., 2, 0] = t*x*z - s*y; m[..., 2, 1] = t*y*z + s*x; m[..., 2, 2] = t*z*z + c
    return m


def ypr_matrix(yaw: np.ndarray, pitch: np.ndarray, bank: np.ndarray) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(bank), radians, vectorised: the fleet's attitude."""
    return (axis_angle_matrix((0, 0, 1), yaw) @ axis_angle_matrix((0, 1, 0), pitch)
            @ axis_angle_matrix((1, 0, 0), bank))


def rotation_vector(r: np.ndarray) -> np.ndarray:
    """Log map: rotation matrices (n, 3, 3) -> rotation vectors (n, 3), radians."""
    r = np.asarray(r, float)
    cos = np.clip((np.trace(r, axis1=-2, axis2=-1) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(cos)
    w = np.stack([r[..., 2, 1] - r[..., 1, 2], r[..., 0, 2] - r[..., 2, 0],
                  r[..., 1, 0] - r[..., 0, 1]], axis=-1)
    sin = np.sin(angle)
    scale = np.where(sin > 1e-9, angle / np.where(sin > 1e-9, 2*sin, 1.0), 0.5)
    return w * scale[..., None]


# ------------------------------------------------------------------ geometry
@dataclass(frozen=True)
class FrameTree:
    """The recorded sensor_geometry: rigid frames and joint axes."""
    frames: Mapping[str, Mapping[str, Any]]

    @classmethod
    def from_run(cls, run: Mapping[str, Any]) -> "FrameTree":
        geometry = run.get("sensor_geometry") or {}
        frames = {frame["name"]: frame for frame in geometry.get("frames", ())}
        if not frames:
            raise ValueError("run.json has no sensor_geometry frames")
        return cls(frames)

    @classmethod
    def from_frames(cls, frames: Sequence[Any]) -> "FrameTree":
        """From sensor_geometry frames as received (eo_network.protocol.GeometryFrameValues)."""
        tree = {f.name: {"name": f.name, "parent": f.parent, "translation_m": list(f.translation_m),
                         "rotation_xyzw": list(f.rotation_xyzw),
                         "joint_axis": None if f.joint_axis is None else list(f.joint_axis)} for f in frames}
        if not tree:
            raise ValueError("sensor_geometry has no frames")
        return cls(tree)

    def for_tower(self, prefix: str) -> "FrameTree":
        """One copied tower's frames with `prefix` removed (tower_b/cam3 -> cam3), so
        every lookup by plain name (sensor_head, pan, cam3) reads that tower. The
        first tower's prefix is "" and its tree is returned unchanged.

        A stacked tower's base hangs from another tower's frame (its base, or its
        sensor head through its pan and tilt joints); that frame's chain to the
        vehicle is kept as `mount:<name>` so it cannot clash with this tower's plain
        names (`mount:pan` and `mount:tilt` are the carrying tower's joints)."""
        if not prefix:
            return self

        def renamed(name: str) -> str:
            if name.startswith(prefix):
                return name[len(prefix):]
            return name if name == "vehicle" else f"mount:{name}"
        frames = {}
        for name, frame in self.frames.items():
            if name.startswith(prefix):
                frames[renamed(name)] = {**frame, "name": renamed(name), "parent": renamed(str(frame["parent"]))}
        if "sensor_head" not in frames:
            raise ValueError(f"sensor_geometry has no {prefix}sensor_head frame")
        outside = [str(f["parent"]) for n, f in self.frames.items()
                   if n.startswith(prefix) and not str(f["parent"]).startswith(prefix)]
        for current in outside:
            while current != "vehicle" and renamed(current) not in frames:
                frame = self.frames.get(current)
                if frame is None:
                    raise ValueError(f"sensor_geometry: {current} does not descend from vehicle")
                frames[renamed(current)] = {**frame, "name": renamed(current),
                                            "parent": renamed(str(frame["parent"]))}
                current = str(frame["parent"])
        return FrameTree(frames)

    def static(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        frame = self.frames[name]
        return np.array(frame["translation_m"], float), quaternion_matrix(frame["rotation_xyzw"])

    def relative(self, name: str, ancestor: str) -> tuple[np.ndarray, np.ndarray]:
        """Pose (translation, rotation) of a fixed frame in an ancestor frame."""
        translation, rotation = np.zeros(3), np.eye(3)
        current = name
        while current != ancestor:
            frame = self.frames.get(current)
            if frame is None:
                raise ValueError(f"sensor_geometry: {name} does not descend from {ancestor}")
            if frame.get("joint_axis") is not None:
                raise ValueError(f"sensor_geometry: {current} is a joint between {name} and {ancestor}")
            t, r = self.static(current)
            translation, rotation = t + r @ translation, r @ rotation
            current = frame["parent"]
        return translation, rotation

    @property
    def mount_joints(self) -> tuple[str, ...]:
        """The carrying tower's joints in this tree (`mount:pan`, `mount:tilt`), if any."""
        return tuple(name for name, frame in self.frames.items()
                     if name.startswith("mount:") and frame.get("joint_axis") is not None)

    def head_in_vehicle(self, pan: np.ndarray, tilt: np.ndarray,
                        mount: Mapping[str, np.ndarray] | None = None) -> np.ndarray:
        """Sensor-head rotation in the vehicle frame from joint angles (n,) -> (n, 3, 3).
        `mount` gives the carrying tower's joint angles for a riding tower."""
        angles = {"pan": pan, "tilt": tilt, **(mount or {})}
        missing = [name for name in self.mount_joints if name not in angles]
        if missing:
            raise ValueError(f"sensor_geometry: the head hangs from joints {missing}; their angles are needed")
        rotation = np.broadcast_to(np.eye(3), np.shape(pan) + (3, 3))
        chain = []
        current = "sensor_head"
        while current != "vehicle":
            chain.append(current)
            current = self.frames[current]["parent"]
        for name in reversed(chain):
            frame = self.frames[name]
            _, static = self.static(name)
            rotation = rotation @ static
            if frame.get("joint_axis") is not None:
                angle = angles[name]
                rotation = rotation @ axis_angle_matrix(frame["joint_axis"], angle)
        return rotation


CAMERA_FRAMES = dict(enumerate(dt.CAMERA_NAMES, start=1))  # catalog; absent frames are skipped


# ------------------------------------------------------------------ truth file
@dataclass
class TargetTruth:
    target_id: str
    target_class: str
    position: np.ndarray            # (n, 3) world, metres
    rotation: np.ndarray            # (n, 3, 3) world from target frame
    centre_local: np.ndarray        # (3,) collision-box centre in the target frame
    half_size: np.ndarray | None    # (3,) collision-box half extents, or None if unknown
    row_offset: int | None          # truth row offset for this class (eo_debug); None = unmeasured
    target_type: str | None = None
    present: np.ndarray | None = None   # (n,) the target is in the scene at this row
    segment: np.ndarray | None = None   # (n,) continuous-motion segment id (changes at respawns)

    def __post_init__(self) -> None:
        n = len(self.position)
        if self.present is None:
            self.present = np.ones(n, bool)
        if self.segment is None:
            self.segment = np.zeros(n, int)

    def continuous(self, a: np.ndarray, b: np.ndarray) -> np.ndarray:
        """Rows a and b (valid indices) are both present and in one motion segment."""
        return self.present[a] & self.present[b] & (self.segment[a] == self.segment[b])

    def centre(self, rows: np.ndarray) -> np.ndarray:
        return self.position[rows] + self.rotation[rows] @ self.centre_local

    def radius(self) -> float | None:
        return None if self.half_size is None else float(np.linalg.norm(self.half_size))


def presence(target_class: str, position: np.ndarray, step_s: float) -> tuple[np.ndarray, np.ndarray]:
    """(present, segment) per truth row: a parked SUMO slot is absent, and a jump
    faster than the class can move (a respawn) starts a new segment."""
    present = np.ones(len(position), bool)
    if target_class == "traffic":
        present = np.abs(position[:, 0] - SUMO_HIDDEN_X_M) > SUMO_HIDDEN_TOLERANCE_M
    breaks = np.zeros(len(position), bool)
    breaks[1:] = present[1:] != present[:-1]
    speed = TRUTH_MAX_SPEED_M_S_BY_CLASS.get(target_class)
    if speed is not None and len(position) > 1:
        breaks[1:] |= np.linalg.norm(np.diff(position, axis=0), axis=1) > speed * step_s
    return present, np.cumsum(breaks)


_presence = presence


class Truth:
    """ground_truth.csv (plus truth_targets.json) as arrays indexed by truth row."""

    def __init__(self, run_dir: Path, step_s: float, *, require_targets: bool = True,
                 head: str = "sensor_head") -> None:
        """`head`: the truth label of the analysed tower's sensor head (`sensor_head`
        for the first tower, `<tower>_sensor_head` for the others)."""
        path = Path(run_dir) / "ground_truth.csv"
        with path.open(newline="", encoding="utf-8") as handle:
            header = next(csv.reader(handle))
        data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
        if data.shape[1] != len(header):
            raise ValueError(f"{path}: rows do not match its header")
        self.step_s = step_s
        self.columns = {name: index for index, name in enumerate(header)}
        self.time = data[:, 0]
        rows = np.rint(self.time / step_s).astype(int)
        if rows.size == 0 or rows[0] != 0 or np.any(np.diff(rows) != 1):
            raise ValueError(f"{path}: rows are not one per step from t=0 "
                             "(a truth row is missing or duplicated)")
        self.count = rows.size
        self._data = data
        self.head_position = self._vector(head)
        self.head_rotation = self._matrix(head)
        if head != "sensor_head" and self.head_position is None:
            raise ValueError(f"{path} has no {head}_* columns")
        self.vehicle_position = self._vector("vehicle")
        self.vehicle_rotation = self._matrix("vehicle")
        self.targets = self._targets(Path(run_dir), require_targets)

    @classmethod
    def from_arrays(cls, step_s: float, time: np.ndarray, head_position: np.ndarray,
                    head_rotation: np.ndarray, targets: Mapping[str, "TargetTruth"], *,
                    vehicle_position: np.ndarray | None = None,
                    vehicle_rotation: np.ndarray | None = None) -> "Truth":
        """Truth from arrays already in memory, one row per step (row r at `time[r]`).

        The live oracle tracker builds a short window of streamed rows this way, so
        the bearing and rate functions below, and the timing rule in `pose_rows` and
        `target_rows`, are the ones the offline analysis uses. Capture steps passed
        to them are then relative to the window's first row.
        """
        self = cls.__new__(cls)
        self.step_s = step_s
        self.time = np.asarray(time, float)
        self.count = self.time.size
        self.columns, self._data = {}, np.empty((self.count, 0))
        self.head_position, self.head_rotation = np.asarray(head_position, float), np.asarray(head_rotation, float)
        self.vehicle_position, self.vehicle_rotation = vehicle_position, vehicle_rotation
        self.targets = dict(targets)
        self.untracked_targets = []
        return self

    def column(self, name: str) -> np.ndarray:
        return self._data[:, self.columns[name]]

    def has(self, name: str) -> bool:
        return name in self.columns

    def _vector(self, prefix: str) -> np.ndarray | None:
        if not self.has(f"{prefix}_x_m"):
            return None
        return np.stack([self.column(f"{prefix}_{axis}_m") for axis in "xyz"], axis=1)

    def _matrix(self, prefix: str) -> np.ndarray | None:
        if not self.has(f"{prefix}_r0c0"):
            return None
        values = np.stack([self.column(f"{prefix}_r{r}c{c}") for r in range(3) for c in range(3)], axis=1)
        return values.reshape(-1, 3, 3)

    def _targets(self, run_dir: Path, required: bool) -> dict[str, TargetTruth]:
        path = run_dir / TARGETS_FILE
        if not path.is_file():
            if required:
                raise ValueError(f"{path} is missing: the run predates target sizes; "
                                 "record it again with --debug-tracking")
            document = {"targets": []}
        else:
            document = json.loads(path.read_text(encoding="utf-8"))
        targets = {}
        for entry in document.get("targets", ()):
            target_id = entry["id"]
            position = self._vector(target_id)
            if position is None:
                raise ValueError(f"{path}: target {target_id} has no ground_truth.csv columns")
            yaw = np.radians(self.column(f"{target_id}_yaw_deg"))
            if entry.get("pose") == POSE_YAW_PITCH_BANK:
                rotation = ypr_matrix(yaw, np.radians(self.column(f"{target_id}_pitch_deg")),
                                      np.radians(self.column(f"{target_id}_bank_deg")))
            elif entry.get("pose") == POSE_YAW:
                rotation = axis_angle_matrix((0, 0, 1), yaw)
            else:
                raise ValueError(f"{path}: target {target_id} has unknown pose {entry.get('pose')!r}")
            lo, hi = entry.get("bounds_min_m"), entry.get("bounds_max_m")
            if "collision" in entry or "visual" in entry:
                _, lo, hi = choose_box(entry)   # the current rule, also for older files
            if lo is None or hi is None:
                centre, half = np.zeros(3), None
            else:
                lo, hi = np.array(lo, float), np.array(hi, float)
                centre, half = (lo + hi) / 2, (hi - lo) / 2
            present, segment = _presence(entry["class"], position, self.step_s)
            targets[target_id] = TargetTruth(target_id, entry["class"], position, rotation,
                                             centre, half, truth_target_row_offset(entry["class"]),
                                             entry.get("type"), present, segment)
        self.untracked_targets = list(document.get("untracked_targets", ()))
        return targets

    # -- rows for a capture step -------------------------------------------------
    def valid(self, rows: np.ndarray) -> np.ndarray:
        return (rows >= 0) & (rows < self.count)

    def pose_rows(self, capture_steps: np.ndarray) -> np.ndarray:
        return np.asarray(capture_steps) + TRUTH_POSE_ROW_OFFSET_STEPS

    def target_rows(self, target: TargetTruth, capture_steps: np.ndarray,
                    row_offset: int | None = None) -> np.ndarray:
        """Truth rows of a target at capture steps (its class's measured offset, or
        an explicit one, as the timing-rule measurement uses)."""
        offset = target.row_offset if row_offset is None else row_offset
        if offset is None:
            raise ValueError(f"no measured truth timing rule for {target.target_class} targets "
                             f"({target.target_id}); see docs/reference/tracking-debug.md")
        return np.asarray(capture_steps) + offset


@dataclass(frozen=True)
class CameraMount:
    camera_id: int
    translation: np.ndarray   # in the sensor_head frame
    rotation: np.ndarray      # sensor_head from camera


def camera_mounts(tree: FrameTree) -> dict[int, CameraMount]:
    mounts = {}
    for camera_id, name in CAMERA_FRAMES.items():
        if name in tree.frames:
            t, r = tree.relative(name, "sensor_head")
            mounts[camera_id] = CameraMount(camera_id, t, r)
    return mounts


def camera_pose(truth: Truth, mount: CameraMount, rows: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """World origin (n, 3) and rotation (n, 3, 3, world from camera) at truth rows."""
    head_r = truth.head_rotation[rows]
    origin = truth.head_position[rows] + head_r @ mount.translation
    return origin, head_r @ mount.rotation


# ------------------------------------------------------------------ bearings
def to_camera(origin: np.ndarray, rotation: np.ndarray, points: np.ndarray) -> np.ndarray:
    """World points (n, 3) into camera axes (n, 3)."""
    return np.einsum("nji,nj->ni", rotation, points - origin)


def bearing_angles(d: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(ax, ay, in_front) for camera-axis directions (n, 3); radians."""
    return np.arctan2(-d[:, 1], d[:, 0]), np.arctan2(-d[:, 2], d[:, 0]), d[:, 0] > 0


def true_bearings(truth: Truth, mount: CameraMount, target: TargetTruth,
                  capture_steps: np.ndarray) -> dict[str, np.ndarray]:
    """True bearing of `target`'s centre at each capture step (timing rule applied).

    Returns ax, ay (rad), range_m, in_front and valid (both truth rows exist and
    the target is in the scene).
    """
    steps = np.asarray(capture_steps, int)
    pose_rows, target_rows = truth.pose_rows(steps), truth.target_rows(target, steps)
    valid = truth.valid(pose_rows) & truth.valid(target_rows)
    pr, tr = np.where(valid, pose_rows, 0), np.where(valid, target_rows, 0)
    valid &= target.present[tr]
    origin, rotation = camera_pose(truth, mount, pr)
    d = to_camera(origin, rotation, target.centre(tr))
    ax, ay, front = bearing_angles(d)
    return {"ax": ax, "ay": ay, "range_m": np.linalg.norm(d, axis=1), "in_front": front,
            "valid": valid, "d": d}


def los_rates(truth: Truth, mount: CameraMount, target: TargetTruth,
              capture_steps: np.ndarray, previous_steps: np.ndarray) -> dict[str, np.ndarray]:
    """True line-of-sight rate with the camera's own rotation removed (deg/s).

    The quantity MeasurementProducer estimates: the world lines of sight at the
    previous and current capture (target minus camera origin, so the camera's
    translation is part of it), both expressed in the camera axes at the current
    capture, converted to angles and differenced over the capture interval.
    """
    now, before = np.asarray(capture_steps, int), np.asarray(previous_steps, int)
    rows = [truth.pose_rows(now), truth.target_rows(target, now),
            truth.pose_rows(before), truth.target_rows(target, before)]
    valid = np.logical_and.reduce([truth.valid(r) for r in rows]) & (now > before)
    pr, tr, pb, tb = (np.where(valid, r, 0) for r in rows)
    valid &= target.continuous(tr, tb)   # no rate across a respawn or a parked slot
    origin_now, rotation_now = camera_pose(truth, mount, pr)
    origin_before, _ = camera_pose(truth, mount, pb)
    d_now = to_camera(origin_now, rotation_now, target.centre(tr))
    # The earlier line of sight, in today's camera axes: rotation removed.
    d_before = np.einsum("nji,nj->ni", rotation_now, target.centre(tb) - origin_before)
    ax1, ay1, front1 = bearing_angles(d_now)
    ax0, ay0, front0 = bearing_angles(d_before)
    dt = np.where(valid, (now - before) * truth.step_s, 1.0)
    return {"x_deg_s": np.degrees(ax1 - ax0) / dt, "y_deg_s": np.degrees(ay1 - ay0) / dt,
            "valid": valid & front1 & front0}


def camera_angular_rate(truth: Truth, mount: CameraMount, capture_steps: np.ndarray,
                        previous_steps: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The camera's mean angular velocity over each interval, in camera axes at the
    current capture (rad/s), from the sensor-head truth; and a validity mask."""
    now, before = np.asarray(capture_steps, int), np.asarray(previous_steps, int)
    pr, pb = truth.pose_rows(now), truth.pose_rows(before)
    valid = truth.valid(pr) & truth.valid(pb) & (now > before)
    pr, pb = np.where(valid, pr, 0), np.where(valid, pb, 0)
    _, r_now = camera_pose(truth, mount, pr)
    _, r_before = camera_pose(truth, mount, pb)
    # R_before^T R_now: rotation from the earlier to the current camera frame, in camera axes.
    delta = np.einsum("nji,njk->nik", r_before, r_now)
    dt = np.where(valid, (now - before) * truth.step_s, 1.0)
    return rotation_vector(delta) / dt[:, None], valid


def apparent_rate(rays: np.ndarray, omega: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Bearing rate (rad/s) a camera rotation `omega` (camera axes) gives a fixed ray.

    Vectorised eo_tracking.motion.apparent_rates: dr/dt = -omega x r.
    """
    dr = -np.cross(omega, rays)
    x, y, z = rays[:, 0], rays[:, 1], rays[:, 2]
    return ((y*dr[:, 0] - x*dr[:, 1]) / (x*x + y*y), (z*dr[:, 0] - x*dr[:, 2]) / (x*x + z*z))


def rays_from_angles(ax: np.ndarray, ay: np.ndarray) -> np.ndarray:
    return np.stack([np.ones_like(ax), -np.tan(ax), -np.tan(ay)], axis=1)


def focal_px(width_px: int, fov_rad: np.ndarray | float) -> np.ndarray:
    return width_px / (2 * np.tan(np.asarray(fov_rad) / 2))
