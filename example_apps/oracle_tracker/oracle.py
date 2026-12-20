"""The oracle tracker: perfect EOM2 measurements from live simulator truth, plus optional faults.

Per camera metadata frame of the selected camera it takes the target's true
bearing at that frame's capture time and its true line-of-sight rate (camera
rotation removed), computed by the offline analyser's own code
(`eo_debug.analysis.truth`) on a short window of streamed truth rows, so the
truth timing rule is applied exactly as in the analysis. It reports them the way
any tracker does: an EOM2 measurement to the tower's tracker port, through
validation, authority and the safety layer. It never commands the tower.

Inputs (configured telemetry protocol): the scene_truth debug stream
(`run_example.py --truth-stream`), the sensor_geometry frame tree and the
selected camera's metadata.
"""
from __future__ import annotations

import csv
import heapq
import json
import math
import selectors
import socket
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np

from eo_debug import truth_target_row_offset
from eo_debug.analysis.truth import (FrameTree, TargetTruth, Truth, apparent_rate, camera_angular_rate,
                                     camera_mounts, los_rates, presence, rays_from_angles, true_bearings,
                                     ypr_matrix, quaternion_matrix)
from eo_tracking.measurement import TrackingMeasurement

from .faults import Faults, focal_px, reported_bearing, reported_feedforward, target_at

#: How long a frame waits for its truth rows before it is skipped (wall seconds).
TRUTH_WAIT_S = 0.1
#: No datagram on any input for this long after data flowed: the simulator has ended.
IDLE_END_S = 5.0
#: No input at all within this long after start: refuse with the reason.
START_TIMEOUT_S = 15.0


@dataclass
class TruthRow:
    head_position: np.ndarray
    head_rotation: np.ndarray
    targets: dict[str, Any]          # id -> SceneTargetValues


class TruthWindow:
    """Reassembles scene_truth parts into one row per step and keeps the recent ones."""

    def __init__(self, step_s: float, capacity: int = 512) -> None:
        self.step_s = step_s
        self.step_ns = round(step_s * 1e9)
        self.capacity = capacity
        self.rows: dict[int, TruthRow] = {}
        self._parts: dict[int, dict[int, Any]] = {}
        self.latest: int | None = None
        self.target_ids: tuple[str, ...] = ()
        self.target_classes: dict[str, str] = {}
        self.incomplete = 0

    def step(self, sim_time_ns: int) -> int:
        return round(sim_time_ns / self.step_ns)

    def add(self, record: Any) -> None:
        values = record.values
        step = self.step(record.sim_time_ns)
        parts = self._parts.setdefault(step, {})
        parts[values.part_index] = values
        if len(parts) < values.part_count:
            return
        del self._parts[step]
        head = values.sensor_head
        if head is None:
            return
        targets = {t.target_id: t for part in (parts[i] for i in range(values.part_count)) for t in part.targets}
        if not self.target_ids:
            self.target_ids = tuple(targets)
            self.target_classes = {i: t.target_class for i, t in targets.items()}
        self.rows[step] = TruthRow(np.array(head.translation_m, float), quaternion_matrix(head.rotation_xyzw),
                                   targets)
        self.latest = step if self.latest is None else max(self.latest, step)
        cutoff = self.latest - self.capacity
        for old in [s for s in self.rows if s < cutoff]:
            del self.rows[old]
        for old in [s for s in self._parts if s < cutoff]:
            del self._parts[old]
            self.incomplete += 1

    def has(self, first: int, last: int) -> bool:
        return all(s in self.rows for s in range(first, last + 1))

    def truth(self, first: int, last: int, target_ids: list[str]) -> Truth:
        """Rows first..last as a `Truth` (row 0 = step `first`) with these targets."""
        rows = [self.rows[s] for s in range(first, last + 1)]
        targets = {}
        for target_id in target_ids:
            items = [row.targets[target_id] for row in rows]
            position = np.array([t.position_m for t in items], float)
            ypr = np.array([t.yaw_pitch_bank_rad for t in items], float)
            rotation = ypr_matrix(ypr[:, 0], ypr[:, 1], ypr[:, 2])
            last_item = items[-1]
            centre = np.zeros(3) if last_item.box_centre_m is None else np.array(last_item.box_centre_m, float)
            half = None if last_item.box_half_size_m is None else np.array(last_item.box_half_size_m, float)
            present, segment = presence(last_item.target_class, position, self.step_s)
            targets[target_id] = TargetTruth(target_id, last_item.target_class, position, rotation, centre, half,
                                             truth_target_row_offset(last_item.target_class), None, present,
                                             segment)
        return Truth.from_arrays(self.step_s, np.arange(first, last + 1) * self.step_s,
                                 np.array([r.head_position for r in rows]),
                                 np.array([r.head_rotation for r in rows]), targets)


@dataclass
class Frame:
    frame_seq: int
    capture_ns: int
    fov_rad: float
    width_px: int
    height_px: int
    arrived_s: float


@dataclass
class OracleStats:
    frames: int = 0
    measurements: int = 0
    sent: int = 0
    cleared: int = 0
    dropped: int = 0
    truth_missing: int = 0
    waiting_geometry: int = 0
    out_of_image: int = 0
    send_errors: int = 0
    undecodable: dict[str, int] = field(default_factory=dict)


class Oracle:
    """Turns frames plus truth into measurements; `handle_*` feed it, `poll` sends."""

    def __init__(self, *, camera_id: int, target_id: str | None, faults: Faults, seed: int, step_s: float,
                 encode: Callable[[TrackingMeasurement], bytes], send: Callable[[bytes], None],
                 clock: Callable[[], float] = time.monotonic, frame_prefix: str = "") -> None:
        self.camera_id = camera_id
        #: The camera's tower's frame prefix in sensor_geometry ("" for the first tower).
        self.frame_prefix = frame_prefix
        self.target_id = target_id
        self.faults = faults
        self.window = TruthWindow(step_s)
        self.encode, self._send, self.clock = encode, send, clock
        seeds = np.random.SeedSequence(seed).spawn(2)
        self.noise_rng, self.drop_rng = np.random.default_rng(seeds[0]), np.random.default_rng(seeds[1])
        self.mount = None
        self.frames: deque[Frame] = deque()
        self.previous: Frame | None = None
        self.locked = False
        self.seq = 0
        self.delayed: list[tuple[float, int, bytes]] = []
        self.stats = OracleStats()
        self.log: list[dict[str, Any]] = []

    # -- inputs ----------------------------------------------------------------
    def handle_geometry(self, values: Any) -> None:
        if self.mount is None:
            mounts = camera_mounts(FrameTree.from_frames(values.frames).for_tower(self.frame_prefix))
            if self.camera_id not in mounts:
                raise ValueError(f"sensor_geometry has no frame for camera {self.camera_id}")
            self.mount = mounts[self.camera_id]

    def handle_truth(self, record: Any) -> None:
        self.window.add(record)
        if self.target_id is None and self.window.target_ids:
            fleet = [i for i in self.window.target_ids if self.window.target_classes[i] == "fleet"]
            if len(fleet) != 1:
                raise ValueError(f"name the target with --target; truth targets: {', '.join(self.window.target_ids)}")
            self.target_id = fleet[0]
        if self.target_id is not None and self.window.target_ids and self.target_id not in self.window.target_ids:
            raise ValueError(f"--target {self.target_id} is not a truth target; truth targets: "
                             f"{', '.join(self.window.target_ids)}")

    def handle_metadata(self, record: Any) -> None:
        values = record.values
        if values.camera_id != self.camera_id:
            return
        self.stats.frames += 1
        self.frames.append(Frame(record.seq, record.sim_time_ns, values.active_fov_rad, values.width_px,
                                 values.height_px, self.clock()))

    # -- processing --------------------------------------------------------------
    def poll(self) -> None:
        """Measure every frame whose truth has arrived; send due measurements."""
        while self.frames:
            frame = self.frames[0]
            if self.mount is None or self.target_id is None:
                self.frames.popleft()
                self.stats.waiting_geometry += 1
                self.previous = frame
                continue
            first, last, previous = self._rows_needed(frame)
            if self.window.has(first, last):
                self.frames.popleft()
                self._measure(frame, first, last, previous)
                self.previous = frame
            elif self.clock() - frame.arrived_s > TRUTH_WAIT_S:
                self.frames.popleft()
                self.stats.truth_missing += 1
                self.previous = frame
            else:
                break
        now = self.clock()
        while self.delayed and self.delayed[0][0] <= now:
            _, _, data = heapq.heappop(self.delayed)
            self._transmit(data)

    def _rows_needed(self, frame: Frame) -> tuple[int, int, Frame | None]:
        k = self.window.step(frame.capture_ns)
        previous = self.previous if (self.previous is not None
                                     and self.previous.frame_seq == frame.frame_seq - 1) else None
        earliest = k if previous is None else min(k, self.window.step(previous.capture_ns))
        return earliest - 1, k, previous

    def _measure(self, frame: Frame, first: int, last: int, previous: Frame | None) -> None:
        f = self.faults
        capture_s = frame.capture_ns / 1e9
        target_id = target_at(f, self.target_id, capture_s)
        if target_id not in self.window.target_ids:
            raise ValueError(f"switch_target_at_s names {target_id}, which is not a truth target")
        truth = self.window.truth(first, last, [target_id])
        target = truth.targets[target_id]
        now_row = np.array([last - first])
        b = true_bearings(truth, self.mount, target, now_row)
        ax, ay = float(b["ax"][0]), float(b["ay"][0])
        focal = focal_px(frame.width_px, frame.fov_rad)
        visible = bool(b["valid"][0] and b["in_front"][0]
                       and abs(focal * math.tan(ax)) <= frame.width_px / 2
                       and abs(focal * math.tan(ay)) <= frame.height_px / 2)
        claim_ns = frame.capture_ns + round(f.capture_shift_ms * 1e6)
        row = {"frame_seq": frame.frame_seq, "capture_ns": frame.capture_ns, "claimed_ns": claim_ns,
               "target": target_id, "true_ax_deg": math.degrees(ax), "true_ay_deg": math.degrees(ay),
               "visible": int(visible)}
        if not visible:
            self.stats.out_of_image += 1
            if self.locked:
                self.locked = False
                self.stats.cleared += 1
                self._queue(TrackingMeasurement(self._next_seq(), frame.frame_seq, max(claim_ns, 0), self.camera_id,
                                                frame.fov_rad, False, False, True, 0.0, 0.0, 0.0, 0.0))
                row["sent"] = "clear"
            self.log.append(row)
            return
        los, rot, ff_valid = (0.0, 0.0), (0.0, 0.0), False
        if previous is not None:
            before = np.array([self.window.step(previous.capture_ns) - first])
            rates = los_rates(truth, self.mount, target, now_row, before)
            omega, ok = camera_angular_rate(truth, self.mount, now_row, before)
            ff_valid = bool(rates["valid"][0] and ok[0])
            if ff_valid:
                los = (float(rates["x_deg_s"][0]), float(rates["y_deg_s"][0]))
                rx, ry = apparent_rate(rays_from_angles(np.array([ax]), np.array([ay])), omega)
                rot = (math.degrees(float(rx[0])), math.degrees(float(ry[0])))
        noise = tuple(self.noise_rng.standard_normal(2)) if f.noise_px else (0.0, 0.0)
        x, y = reported_bearing(f, ax, ay, frame.width_px, frame.height_px, frame.fov_rad, noise)
        ffx, ffy = (reported_feedforward(f, los, rot, frame.width_px, frame.fov_rad) if ff_valid
                    else (0.0, 0.0))
        row.update({"reported_x_deg": x, "reported_y_deg": y, "true_ff_x_deg_s": los[0],
                    "true_ff_y_deg_s": los[1], "rotation_x_deg_s": rot[0], "rotation_y_deg_s": rot[1],
                    "reported_ff_x": ffx, "reported_ff_y": ffy, "ff_valid": int(ff_valid)})
        self.stats.measurements += 1
        dropped = bool(f.drop_fraction and self.drop_rng.random() < f.drop_fraction)
        if dropped:
            self.stats.dropped += 1
            row["sent"] = "dropped"
        else:
            self.locked = True
            self._queue(TrackingMeasurement(self._next_seq(), frame.frame_seq, max(claim_ns, 0), self.camera_id,
                                            frame.fov_rad, True, ff_valid, True, x, y, ffx, ffy))
            row["sent"] = "valid"
        self.log.append(row)

    def _next_seq(self) -> int:
        self.seq += 1
        return self.seq

    def _queue(self, measurement: TrackingMeasurement) -> None:
        data = self.encode(measurement)
        delay = self.faults.extra_latency_ms / 1000.0
        if delay > 0:
            heapq.heappush(self.delayed, (self.clock() + delay, measurement.seq, data))
        else:
            self._transmit(data)

    def _transmit(self, data: bytes) -> None:
        try:
            self._send(data)
            self.stats.sent += 1
        except OSError:
            self.stats.send_errors += 1

    def next_due_s(self) -> float | None:
        return self.delayed[0][0] if self.delayed else None

    # -- output ------------------------------------------------------------------
    def write_outputs(self, output: Path, identity: dict[str, Any]) -> None:
        columns = ["frame_seq", "capture_ns", "claimed_ns", "target", "visible", "sent", "true_ax_deg",
                   "true_ay_deg", "reported_x_deg", "reported_y_deg", "true_ff_x_deg_s", "true_ff_y_deg_s",
                   "rotation_x_deg_s", "rotation_y_deg_s", "reported_ff_x", "reported_ff_y", "ff_valid"]
        with (output / "oracle_measurements.csv").open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, columns, restval="", lineterminator="\n")
            writer.writeheader()
            writer.writerows(self.log)
        stats = {k: v for k, v in vars(self.stats).items()}
        document = {**identity, "target": self.target_id, "faults": self.faults.describe(),
                    "stats": stats, "truth_incomplete_steps": self.window.incomplete}
        (output / "oracle_run.json").write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")


def run(*, oracle: Oracle, sockets: dict[str, socket.socket], decode: Callable[[bytes, str], Any],
        metadata_channel: str, seconds: float, on_tick: Callable[[], None] | None = None) -> str:
    """Select loop over the inputs until `seconds` wall seconds after the first frame,
    or until the simulator stops sending. Returns the reason it stopped."""
    selector = selectors.DefaultSelector()
    for name, handle in sockets.items():
        handle.setblocking(False)
        selector.register(handle, selectors.EVENT_READ, name)
    from eo_network.protocol import ProtocolError
    started = time.monotonic()
    first_frame = last_input = None
    try:
        while True:
            now = time.monotonic()
            if first_frame is not None and now - first_frame >= seconds:
                return "duration reached"
            if last_input is not None and now - last_input > IDLE_END_S:
                return "simulator stopped sending"
            if last_input is None and now - started > START_TIMEOUT_S:
                missing = [n for n, s in (("scene_truth", oracle.window.latest), ("sensor_geometry", oracle.mount))
                           if s is None]
                raise TimeoutError(f"no simulator data within {START_TIMEOUT_S:g} s; start the simulator with "
                                   f"run_example.py --truth-stream first (missing: {', '.join(missing) or 'frames'})")
            due = oracle.next_due_s()
            timeout = 0.002 if due is None else max(0.0, min(0.002, due - now))
            for key, _ in selector.select(timeout):
                name, handle = key.data, key.fileobj
                while True:
                    try:
                        data = handle.recv(65536)
                    except (BlockingIOError, InterruptedError):
                        break
                    except ConnectionResetError:     # Windows: ICMP from an earlier send
                        continue
                    channel = metadata_channel if name == "metadata" else name
                    try:
                        record = decode(data, channel)
                    except ProtocolError as error:
                        oracle.stats.undecodable[error.reason] = oracle.stats.undecodable.get(error.reason, 0) + 1
                        continue
                    if record is None:
                        continue
                    last_input = time.monotonic()
                    if name == "scene_truth":
                        oracle.handle_truth(record)
                    elif name == "sensor_geometry":
                        oracle.handle_geometry(record.values)
                    else:
                        oracle.handle_metadata(record)
                        if first_frame is None:
                            first_frame = last_input
            oracle.poll()
            if on_tick is not None:
                on_tick()
    finally:
        selector.close()
