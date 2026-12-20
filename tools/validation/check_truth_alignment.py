#!/usr/bin/env python3
"""Measure the truth timing rule: which ground_truth.csv row matches a camera frame.

Launches its own headless `single_drone --debug-tracking` simulator, receives
camera 1 and 3 frames with their metadata, and finds the drone in each frame (the
pixels that differ from a per-pixel median background taken while the tower is
still, NumPy only). Afterwards it
projects the truth target position into the camera, from the sensor-head truth
pose and the configured camera mount, using the truth row at offsets -2..+2 steps
from the frame's capture step, and reports the residual per offset.

Phases (OP1 manual nudges; no tracker runs, the tower stays in MANUAL):
  0-22 s   tower at home: the target passes across camera 1 and dwells at each end
  22-29 s  pan and tilt toward the +y end of the pass
  31-60 s  tower still: in camera 3's 8 deg view the target decelerates, dwells
           and accelerates back (camera 1 still sees it too)
  61-72 s  pan sweeps: sensor-head yaw readback against the encoder pan

A centroid offset along the flight direction looks like a time lag at constant
speed, so each camera needs frames at different speeds within one heading. Camera
1 sees whole passes; camera 3 is aimed where the target slows down.

The target's visual centroid differs from its model origin, and that bias can
depend on its heading. Residuals are therefore compared after removing one mean
per truth-heading group; within a heading, moving and hovering frames decide the
offset. `--analyse <dir>` re-runs the analysis on an existing output directory.

City cars and pedestrians are recorded as pose-tracked readbacks (the pose
Webots reports after a step), the drone as its commanded pose. The scene also
records the drone's readback, and the check finds the offset j at which readback
row k equals commanded row k+j while the drone moves. Frame k then shows readback
row k + (target offset - j): the rule for the readback classes follows from the
image-measured drone rule without imaging cars, which the city scene makes
unreliable (cars move along the line of sight, queue beside the tower and do not
fit camera 3's view).

With several towers it measures on the tower that carries cameras 1 and 3: that
tower's OP1 port, truth columns (`<tower>_sensor_head_*`), recording
(`operator/<tower>/tracking_debug/`) and camera mounts. The tower is written to
OUTPUT/tower.json for `--analyse`.

Usage:
  python tools/validation/check_truth_alignment.py --output outputs/<new_dir>
  python tools/validation/check_truth_alignment.py --analyse outputs/<dir>
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import socket
import struct
import subprocess
import sys
import time
import zlib
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "examples"))

STEP_S = 0.008
OFFSETS = range(-2, 3)
MEMBER = "single_target"
CAMERAS = {1: "cam1", 3: "cam3"}
DETECTION_FIELDS = ("camera_id", "frame_seq", "capture_ns", "fov_rad", "u_px", "v_px",
                    "pixels", "weight")
#: Detection gate around the offset-0 prediction. Neighbouring offsets differ by
#: under 1 px on camera 1 and about 7 px on camera 3 at the pass's top speed.
GATE_PX = {1: 15.0, 3: 80.0}

class Tower:
    """The measured tower: the one that carries cameras 1 and 3."""

    def __init__(self, name: str = "tower_a", first: bool = True, frame_prefix: str = "",
                 operator_port: int = 5800, command_port: int = 5820) -> None:
        self.name, self.first, self.frame_prefix = name, first, frame_prefix
        self.operator_port, self.command_port = operator_port, command_port

    @classmethod
    def from_layout(cls, root: Path = ROOT) -> "Tower":
        from eo_acquisition.config_loader import camera_tower, load_layout
        from eo_network.config import load_network_config
        spec = camera_tower(root, [CAMERAS[c] for c in sorted(CAMERAS)],
                            "check_truth_alignment.py (it detects the drone on cam1 and cam3)")
        operator = int(json.loads((root / "config/operator.json").read_text(encoding="utf-8"))["port"])
        ports = load_network_config(root).tower_ports(spec.port_block, operator)
        return cls(spec.name, spec.name == load_layout(root).towers[0].name, spec.frame_prefix,
                   ports.operator_port, ports.command_port)

    @classmethod
    def from_json(cls, path: Path) -> "Tower":
        """The tower a check directory measured (the first tower before tower.json existed)."""
        return cls(**json.loads(path.read_text(encoding="utf-8"))) if path.is_file() else cls()

    def to_json(self) -> str:
        return json.dumps(vars(self), indent=2) + "\n"

    @property
    def owned_ports(self) -> tuple[int, int]:
        """OP1 manual and tracker ports the tower binds."""
        return self.operator_port, self.command_port

    @property
    def started_line(self) -> str:
        return "[operator] OP1 manual on" if self.first else f"[operator] {self.name}: OP1 manual on"

    @property
    def truth_head(self) -> str:
        return "sensor_head" if self.first else f"{self.name}_sensor_head"

    @property
    def steps(self) -> str:
        return "operator/tracking_debug/steps.csv" if self.first else f"operator/{self.name}/tracking_debug/steps.csv"


# -- detection (NumPy only) --------------------------------------------------------
class Background:
    """Per-pixel median of frames sampled every `period_s` while the tower is still.

    Terrain, poles and sky are static and cancel; the moving target remains. It
    dwells at most ~1 s, so it is in at most 2 of 9 samples and the median drops it.
    """

    def __init__(self, period_s: float = 0.5, samples: int = 9, minimum: int = 5):
        self.period_s, self.samples, self.minimum = period_s, samples, minimum
        self.reset()

    def reset(self) -> None:
        self.frames, self.next_t, self.median = [], None, None

    def offer(self, t: float, luma: np.ndarray) -> None:
        if self.next_t is not None and t < self.next_t:
            return
        self.frames = (self.frames + [luma.copy()])[-self.samples:]
        self.next_t = t + self.period_s
        if len(self.frames) >= self.minimum:
            self.median = np.median(np.stack(self.frames), axis=0).astype(np.float32)


def detect(luma: np.ndarray, background: np.ndarray, deviation: float = 12.0,
           max_pixels: int = 5000):
    """Centroid of the strongest blob that differs from the static background."""
    diff = np.abs(luma.astype(np.float32) - background)
    mask = diff > deviation
    if not mask.any():
        return None
    # Join fragments (propellers) with a one-pixel dilation before labelling.
    grown = mask.copy()
    grown[1:] |= mask[:-1]; grown[:-1] |= mask[1:]
    grown[:, 1:] |= mask[:, :-1]; grown[:, :-1] |= mask[:, 1:]
    labels = _label(grown)
    best, best_weight = None, 0.0
    for label in range(1, labels.max() + 1):
        rows, cols = np.nonzero((labels == label) & mask)
        if rows.size == 0 or rows.size > max_pixels:
            continue
        weights = diff[rows, cols]
        total = float(weights.sum())
        if total > best_weight:
            best_weight = total
            best = (float((cols * weights).sum() / total), float((rows * weights).sum() / total),
                    int(rows.size), total)
    return best


def _label(mask: np.ndarray) -> np.ndarray:
    """4-connected component labels (iterative flood fill on the few mask pixels)."""
    labels = np.zeros(mask.shape, np.int32)
    current = 0
    height, width = mask.shape
    for start in zip(*np.nonzero(mask)):
        if labels[start]:
            continue
        current += 1
        stack = [start]
        labels[start] = current
        while stack:
            r, c = stack.pop()
            for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if 0 <= nr < height and 0 <= nc < width and mask[nr, nc] and not labels[nr, nc]:
                    labels[nr, nc] = current
                    stack.append((nr, nc))
    return labels


def write_png(path: Path, gray: np.ndarray) -> None:
    height, width = gray.shape
    raw = b"".join(b"\x00" + gray[row].tobytes() for row in range(height))

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF))
    path.write_bytes(b"\x89PNG\r\n\x1a\n"
                     + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


# -- live run --------------------------------------------------------------------
def ports_free(tower: Tower) -> list[int]:
    busy = []
    for port in tower.owned_ports:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(("127.0.0.1", port))
        except OSError:
            busy.append(port)
        finally:
            sock.close()
    return busy


def record(output: Path, duration_s: float, tower: Tower) -> None:
    import yaml
    from client_common import FrameJoin, OperatorPeer, UdpInputs, wire
    from tracker.config import load_config
    from tracker.video_receiver import VideoReceiverWorker

    busy = ports_free(tower)
    if busy:
        raise SystemExit(f"ports {busy} are in use: another simulator or client is running")
    run_dir = output / "run"
    launcher = (output / "launcher.txt").open("w", encoding="utf-8")
    sim = subprocess.Popen(
        [sys.executable, "scripts/run_example.py", "single_drone", "--headless", "--quit",
         "--duration", f"{duration_s:g}", "--debug-tracking", "--output", str(run_dir)],
        cwd=ROOT, stdout=launcher, stderr=subprocess.STDOUT)
    cfg = load_config(ROOT / "example_apps/tracker/config/tracker.yaml", ROOT, tower=tower.name)
    network = yaml.safe_load((ROOT / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    host = network["outbound"]["host"]
    endpoints = {name + "_metadata": (host, value["port"])
                 for name, value in network["outbound"]["video_metadata"].items()}
    inputs = workers = peer = None
    detections = (output / "detections.csv").open("w", newline="", encoding="utf-8")
    writer = csv.writer(detections, lineterminator="\n")
    writer.writerow(DETECTION_FIELDS)
    counts = defaultdict(int)
    try:
        deadline = time.monotonic() + 120
        started = False
        while time.monotonic() < deadline and sim.poll() is None and not started:
            log = run_dir / "webots.log"
            started = log.exists() and tower.started_line in log.read_text(encoding="utf-8", errors="replace")
            time.sleep(0.3)
        if not started:
            raise SystemExit("SIMULATOR DID NOT START")
        print("simulator started", flush=True)
        inputs = UdpInputs(endpoints)
        workers = [VideoReceiverWorker(camera, cfg) for camera in cfg.cameras
                   if camera.camera_id in CAMERAS]
        for worker in workers:
            worker.start()
        join = FrameJoin([c for c in cfg.cameras if c.camera_id in CAMERAS], cfg.payload_type)
        peer = OperatorPeer((cfg_manual_host(), tower.operator_port))
        plan = nudge_plan(tower.frame_prefix)
        next_ping, saved = 0.0, set()
        backgrounds = {camera_id: Background() for camera_id in CAMERAS}
        settle_until = 0.5
        while sim.poll() is None:
            for name, data in inputs.read():
                header, payload = wire.decode(data)
                values = wire.decode_camera_metadata(payload)
                if values["camera_id"] in CAMERAS:
                    join.add_metadata(header, values)
            for worker in workers:
                frame = worker.slot.take()
                if frame is not None:
                    join.add_frame(frame)
            for frame, header, values in join.take():
                luma = np.ascontiguousarray(frame.yuyv[:, :, 0])
                t = header.sim_time_ns / 1e9
                background = backgrounds[frame.camera_id]
                if t < settle_until:
                    background.reset()
                    continue
                background.offer(t, luma)
                if background.median is None:
                    continue
                found = detect(luma, background.median)
                counts[(frame.camera_id, found is not None)] += 1
                for mark in (5, 15, 30, 40):
                    if t >= mark and (frame.camera_id, mark) not in saved:
                        saved.add((frame.camera_id, mark))
                        write_png(output / f"cam{frame.camera_id}_t{mark:02d}.png", luma)
                if found is not None:
                    writer.writerow((frame.camera_id, header.seq, header.sim_time_ns,
                                     repr(values["active_fov_rad"]), f"{found[0]:.4f}",
                                     f"{found[1]:.4f}", found[2], f"{found[3]:.1f}"))
            status = peer.poll()
            now = status.get("sim_time_s") if status else None
            while now is not None and plan and plan[0][0] <= now:
                _, axis, sign = plan.pop(0)
                peer.send("NUDGE", axis, sign, "fast")
                settle_until = now + 2.0  # the tower moves: restart the backgrounds
            if time.monotonic() >= next_ping:
                peer.send("PING")
                next_ping = time.monotonic() + 0.1
        print("simulator exited", sim.wait(120), flush=True)
    finally:
        detections.close()
        for item in (inputs, peer):
            if item is not None:
                item.close()
        for worker in workers or ():
            worker.close()
        if sim.poll() is None:
            sim.terminate()
            sim.wait(30)
    (output / "receive_counts.json").write_text(json.dumps(
        {f"camera{cam}_{'found' if ok else 'missed'}": n for (cam, ok), n in counts.items()},
        indent=2) + "\n", encoding="utf-8")


def cfg_manual_host() -> str:
    return json.loads((ROOT / "config/operator.json").read_text(encoding="utf-8"))["bind_host"]


#: Camera 3 aim: a point of the pass near its +y end (x, y, z in m), where the
#: target decelerates into its dwell.
CAMERA3_AIM_M = (24.0, 8.3, 8.0)
#: The first tower's head height the aim was chosen with (m); a tower whose
#: head stands elsewhere aims from its own camera 3 at home.
HEAD_HEIGHT_M = 0.9


def nudge_plan(frame_prefix: str = "", root: Path = ROOT) -> list[tuple[float, str, str]]:
    """(sim time s, axis, sign) fast 1-degree nudges. OP1 pan +1 is left, tilt -1 up."""
    origin = (0.0, 0.0, HEAD_HEIGHT_M)
    if frame_prefix:
        from eo_runtime.geometry import home_poses, load_tower_geometry
        origin = home_poses(load_tower_geometry(root).frames)[frame_prefix + CAMERAS[3]][0]
    x, y, z = (a - o for a, o in zip(CAMERA3_AIM_M, origin))
    pan = math.degrees(math.atan2(y, x))
    elevation = math.degrees(math.atan2(z, math.hypot(x, y)))
    moves = [("pan", "1")] * round(pan) + [("tilt", "-1")] * round(elevation)
    plan = [(22.0 + 0.2 * i, axis, sign) for i, (axis, sign) in enumerate(moves)]
    t = 61.0
    for sign, count in (("1", 8), ("-1", 16), ("1", 8)):  # pan left, right, back
        for _ in range(count):
            plan.append((t, "pan", sign))
            t += 0.15
        t += 1.0
    return plan


# -- analysis --------------------------------------------------------------------
def load_truth(run_dir: Path):
    with (run_dir / "ground_truth.csv").open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    index = {round(float(row["sim_time_s"]) / STEP_S): row for row in rows}

    def matrix(row, label):
        return np.array([[float(row[f"{label}_r{r}c{c}"]) for c in range(3)] for r in range(3)])

    def vector(row, prefix):
        return np.array([float(row[f"{prefix}_{axis}_m"]) for axis in "xyz"])
    return index, matrix, vector


def camera_mount(camera_id: int, frame_prefix: str = "", root: Path = ROOT) -> np.ndarray:
    from eo_runtime.geometry import load_tower_geometry
    name = frame_prefix + CAMERAS[camera_id]
    for frame in load_tower_geometry(root).frames:
        if frame.name == name:
            if frame.parent != frame_prefix + "sensor_head" or frame.rotation_xyzw != (0.0, 0.0, 0.0, 1.0):
                raise ValueError("this check assumes an unrotated camera on the sensor head")
            return np.array(frame.translation_m)
    raise KeyError(name)


def base_rotation(frame_prefix: str = "", root: Path = ROOT) -> np.ndarray:
    """The tower base's rotation in the vehicle frame at home (identity for an
    unrotated mount; a riding tower's carrier stays home during this check)."""
    from eo_runtime.geometry import home_poses, load_tower_geometry, rotate
    q = home_poses(load_tower_geometry(root).frames)[frame_prefix + "tower_base"][1]
    return np.array([rotate(q, axis) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]).T


def project(row, matrix, vector, mount, fov, width=640, height=512, head="sensor_head"):
    rotation = matrix(row, head)
    camera = vector(row, head) + rotation @ mount
    d = rotation.T @ (vector(row, MEMBER) - camera)  # x forward, y left, z up
    focal = width / (2 * math.tan(fov / 2))
    return ((width - 1) / 2 + focal * (-d[1] / d[0]), (height - 1) / 2 + focal * (-d[2] / d[0]))


def head_angles(row, matrix, head="sensor_head", base=np.eye(3)):
    """Sensor-head pan/tilt relative to the tower base (`base`: its rotation in
    the vehicle frame): R = Rz(pan) Ry(tilt)."""
    r = (matrix(row, "vehicle") @ base).T @ matrix(row, head)
    return math.atan2(r[1, 0], r[0, 0]), math.atan2(-r[2, 0], math.hypot(r[0, 0], r[1, 0]))


def analyse(output: Path) -> dict:
    run_dir = output / "run"
    tower = Tower.from_json(output / "tower.json")
    truth, matrix, vector = load_truth(run_dir)
    with (output / "detections.csv").open(newline="", encoding="utf-8") as handle:
        detections = list(csv.DictReader(handle))
    steps_path = run_dir / tower.steps
    with steps_path.open(newline="", encoding="utf-8") as handle:
        steps = {round(float(r["sim_time_s"]) / STEP_S): r for r in csv.DictReader(handle)}
    report = {"step_s": STEP_S, "tower": tower.name, "cameras": {}, "head_vs_encoder": None}
    windows = {1: ((0.5, 21.5), (31.0, 60.0)), 3: ((31.0, 60.0),)}
    margins = {1: 10.0, 3: 45.0}  # keep the whole target inside the image
    for camera_id in CAMERAS:
        mount = camera_mount(camera_id, tower.frame_prefix)
        samples, rejected = [], 0
        for det in detections:
            if int(det["camera_id"]) != camera_id:
                continue
            t = int(det["capture_ns"]) / 1e9
            k = round(t / STEP_S)
            if (not any(lo <= t <= hi for lo, hi in windows[camera_id])
                    or any(k + j not in truth for j in OFFSETS) or k not in steps):
                continue
            row = truth[k]
            if any(abs(float(steps[k][name] or 0.0)) > 1e-3 for name in
                   ("measured_pan_rate_rad_s", "measured_tilt_rate_rad_s")):
                continue  # the tower must be still for the target-timing check
            heading = round(float(row[f"{MEMBER}_yaw_deg"]) / 30.0) % 12
            moving = float(row[f"{MEMBER}_speed_m_s"]) > 0.1
            measured = np.array([float(det["u_px"]), float(det["v_px"])])
            predicted = {j: np.array(project(truth[k + j], matrix, vector, mount,
                                             float(det["fov_rad"]), head=tower.truth_head)) for j in OFFSETS}
            # Gate out other moving things (the target's shadow on the ground) and
            # frames without the target. The gate is many times wider than the
            # spacing between neighbouring offsets, so it cannot favour one.
            if np.abs(measured - predicted[0]).max() > GATE_PX[camera_id]:
                rejected += 1
                continue
            u, v = predicted[0]
            margin = margins[camera_id]
            if not (margin <= u <= 639 - margin and margin <= v <= 511 - margin):
                continue
            samples.append((heading, moving, measured, predicted))
        report["cameras"][str(camera_id)] = {**camera_report(samples),
                                             "gate_px": GATE_PX[camera_id],
                                             "rejected_outside_gate": rejected}
    report["head_vs_encoder"] = head_report(truth, matrix, steps, tower.truth_head,
                                            base_rotation(tower.frame_prefix))
    report["readback"] = readback_report(truth, matrix, vector)
    report["rule"] = choose_rule(report)
    return report


def camera_report(samples) -> dict:
    if len(samples) < 20:
        return {"frames": len(samples), "note": "too few detections"}
    result = {"frames": len(samples),
              "moving_frames": sum(1 for _, moving, *_ in samples if moving),
              "heading_groups": sorted({h for h, *_ in samples}), "offsets": {}}
    for j in OFFSETS:
        residuals = np.array([m - p[j] for _, _, m, p in samples])
        groups = defaultdict(list)
        for (heading, *_), r in zip(samples, residuals):
            groups[heading].append(r)
        within = np.concatenate([np.array(v) - np.mean(v, axis=0) for v in groups.values()])
        result["offsets"][str(j)] = {
            "mean_bias_px": [round(float(v), 3) for v in residuals.mean(axis=0)],
            "rms_after_global_bias_px": round(float(np.sqrt(((residuals - residuals.mean(axis=0)) ** 2)
                                                             .sum(axis=1).mean())), 4),
            "rms_after_heading_bias_px": round(float(np.sqrt((within ** 2).sum(axis=1).mean())), 4),
        }
    # Continuous lag estimate within heading groups: residual(j=0) = b_heading + v * lag.
    lag_num = lag_den = 0.0
    groups = defaultdict(list)
    for heading, _, measured, predicted in samples:
        velocity = (predicted[1] - predicted[-1]) / (2 * STEP_S)  # px/s from truth
        groups[heading].append((measured - predicted[0], velocity))
    for items in groups.values():
        r = np.array([a for a, _ in items]); v = np.array([b for _, b in items])
        r -= r.mean(axis=0); v -= v.mean(axis=0)
        lag_num += float((r * v).sum()); lag_den += float((v * v).sum())
    # residual = measured - predicted(t); a later-than-t truth row fits when lag > 0.
    result["continuous_offset_steps"] = round(lag_num / lag_den / STEP_S, 3) if lag_den else None
    result["best_offset"] = int(min(result["offsets"], key=lambda j: result["offsets"][j]
                                    ["rms_after_heading_bias_px"]))
    return result


def head_report(truth, matrix, steps, head="sensor_head", base=np.eye(3)) -> dict:
    keys = sorted(k for k in steps if k - 2 in truth and k + 2 in truth)
    moving = [k for k in keys if steps[k]["measured_pan_rate_rad_s"]
              and abs(float(steps[k]["measured_pan_rate_rad_s"])) > 0.05]
    if len(moving) < 20:
        return {"steps": len(moving), "note": "too few panning steps"}
    out = {"panning_steps": len(moving), "offsets": {}}
    for j in OFFSETS:
        pan_err, tilt_err = [], []
        for k in moving:
            pan, tilt = head_angles(truth[k + j], matrix, head, base)
            pan_err.append(math.remainder(pan - float(steps[k]["pan_rad"]), math.tau))
            tilt_err.append(tilt - float(steps[k]["tilt_rad"]))
        pan_err, tilt_err = np.array(pan_err), np.array(tilt_err)
        out["offsets"][str(j)] = {
            "pan_mean_mrad": round(float(pan_err.mean() * 1e3), 4),
            "pan_rms_mrad": round(float(np.sqrt((pan_err ** 2).mean()) * 1e3), 4),
            "tilt_mean_mrad": round(float(tilt_err.mean() * 1e3), 4),
        }
    out["best_offset"] = int(min(out["offsets"], key=lambda j: out["offsets"][j]["pan_rms_mrad"]))
    return out


def readback_report(truth, matrix, vector) -> dict | None:
    """The target's tracked readback at row k against its commanded pose at row k+j.

    Cars and pedestrians are recorded as tracked readbacks, the pose Webots
    reports after a step; the drone is recorded as its commanded pose. Camera
    images measure the commanded pose's offset; the offset j at which readback
    row k equals commanded row k+j carries it over to the readback classes.
    Hovering steps fit every offset, so only moving steps count.
    """
    from eo_debug.analysis.truth import rotation_vector, ypr_matrix
    readback = f"{MEMBER}_readback"
    first = truth[min(truth)]
    if f"{readback}_x_m" not in first:
        return None
    keys = [k for k in sorted(truth) if k >= 1 and all(k + j in truth for j in OFFSETS)
            and float(truth[k][f"{MEMBER}_speed_m_s"]) > 0.1]
    if len(keys) < 20:
        return {"steps": len(keys), "note": "too few moving steps"}
    step_motion = np.array([np.linalg.norm(vector(truth[k], MEMBER) - vector(truth[k - 1], MEMBER))
                            for k in keys])
    measured = np.array([vector(truth[k], readback) for k in keys])
    measured_r = np.array([matrix(truth[k], readback) for k in keys])
    out = {"moving_steps": len(keys),
           "median_step_motion_mm": round(float(np.median(step_motion)) * 1e3, 4), "offsets": {}}
    for j in OFFSETS:
        rows = [truth[k + j] for k in keys]
        commanded = np.array([vector(row, MEMBER) for row in rows])
        angles = np.radians([[float(row[f"{MEMBER}_{name}_deg"]) for name in ("yaw", "pitch", "bank")]
                             for row in rows])
        r_cmd = ypr_matrix(angles[:, 0], angles[:, 1], angles[:, 2])
        error = measured - commanded
        rotation = np.linalg.norm(rotation_vector(np.einsum("nji,njk->nik", r_cmd, measured_r)), axis=1)
        out["offsets"][str(j)] = {
            "position_rms_mm": round(float(np.sqrt((error ** 2).sum(axis=1).mean())) * 1e3, 4),
            "position_max_mm": round(float(np.linalg.norm(error, axis=1).max()) * 1e3, 4),
            "horizontal_max_mm": round(float(np.linalg.norm(error[:, :2], axis=1).max()) * 1e3, 4),
            "vertical_mean_mm": round(float(error[:, 2].mean()) * 1e3, 4),
            "rotation_max_mrad": round(float(rotation.max()) * 1e3, 4),
        }
    best = min(out["offsets"], key=lambda j: out["offsets"][j]["position_rms_mm"])
    motion = out["median_step_motion_mm"]
    # Matched: the best offset is far inside one step of motion and every other
    # offset is at least half a step away.
    out["best_offset"] = int(best)
    out["matched"] = (out["offsets"][best]["position_rms_mm"] < 0.05 * motion
                      and all(v["position_rms_mm"] > 0.5 * motion
                              for j, v in out["offsets"].items() if j != best))
    return out


def choose_rule(report) -> dict:
    target = {cam: data.get("best_offset") for cam, data in report["cameras"].items()}
    head = report["head_vs_encoder"].get("best_offset") if report["head_vs_encoder"] else None
    agreed = {v for v in target.values() if v is not None}
    consistent = len(agreed) == 1 and head is not None
    from eo_debug import (TRUTH_POSE_ROW_OFFSET_STEPS, TRUTH_TARGET_ROW_OFFSET_STEPS,
                          TRUTH_TIMING_RULE, truth_target_row_offset)
    rule = {"target_offset_steps_by_camera": target, "head_offset_steps": head,
            "consistent": consistent, "recorded_rule": TRUTH_TIMING_RULE,
            "matches_recorded_rule": consistent and agreed == {TRUTH_TARGET_ROW_OFFSET_STEPS}
                                     and head == TRUTH_POSE_ROW_OFFSET_STEPS}
    readback = report.get("readback")
    if readback and readback.get("matched") and len(agreed) == 1:
        # Frame k shows commanded row k+T and readback row k equals commanded row
        # k+j, so frame k shows readback row k+T-j.
        offset = next(iter(agreed)) - readback["best_offset"]
        recorded = {c: truth_target_row_offset(c) for c in ("traffic", "pedestrian")}
        rule["readback_target_offset_steps"] = offset
        rule["recorded_readback_offsets"] = recorded
        rule["matches_recorded_readback_rule"] = all(v == offset for v in recorded.values())
    else:
        rule["readback_target_offset_steps"] = None
    return rule


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--output", type=Path, help="a new directory for this check")
    group.add_argument("--analyse", type=Path, help="re-analyse an existing check directory")
    parser.add_argument("--duration", type=float, default=75.0)
    args = parser.parse_args()
    if args.output is not None:
        from eo_acquisition.config_loader import ConfigError
        try:
            tower = Tower.from_layout()
        except ConfigError as error:
            raise SystemExit(str(error)) from None
        output = args.output.resolve()
        output.mkdir(parents=True, exist_ok=False)
        (output / "tower.json").write_text(tower.to_json(), encoding="utf-8")
        print(f"measuring on {tower.name}", flush=True)
        record(output, args.duration, tower)
    else:
        output = args.analyse.resolve()
    report = analyse(output)
    (output / "alignment.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
