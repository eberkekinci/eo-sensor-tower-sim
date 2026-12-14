"""Synthetic --debug-tracking runs for the analyser tests (written at test time).

`build_run(directory, Faults(...))` simulates a tracking run and writes a run
directory in the recorder's formats with the real writers: ground_truth.csv
through eo_debug.ground_truth and RecordLog, truth_targets.json through
eo_debug.target_extent, the tower files through RecordLog with the tower
recorder's own columns and format specs, run.json with the tower's identity
keys. The loop is closed with the real track controller (TrackingPid, or the
example controller):

  target motion -> truth -> tracker model (faults) -> packets (latency) ->
  tower (authority, expiry, resets) -> controller -> safety clip ->
  motor model (faults) -> encoders and gyro (faults) -> sensor-head pose

The scene: a still vehicle at the origin with the configured tower geometry,
two drones flying smooth figures about 35 m away ("single_target", followed by
default, and "other_target", 5 m to its left), camera 1 at 70 deg rendering
every 5th step. The truth timing rule holds by construction: a frame captured
at step k shows the target's truth row k - 1 and the sensor head's row k.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from types import MappingProxyType, SimpleNamespace
from typing import Any

import numpy as np

from eo_debug import RecordLog
from eo_debug import target_extent as te
from eo_debug.analysis.truth import FrameTree, axis_angle_matrix, camera_mounts, rotation_vector
from eo_debug.ground_truth import truth_layout, truth_values
from eo_debug.tower import FRAME_COLUMNS, FRAME_METADATA_COLUMNS, PACKET_COLUMNS, STEP_COLUMNS, _columns
from eo_runtime.paths import set_project_root
from eo_tracking.config import load_tracking_config
from eo_tracking.controller import CameraModel, ControllerSetup, ResetEvent, describe_loop_model
from eo_tracking.motion import GyroPoint

ROOT = Path(__file__).resolve().parents[1]
set_project_root(ROOT)
STEP = 0.008
FRAME_STEPS = 5
WIDTH, HEIGHT = 640, 512
FOV = 1.2217304763960306          # 70 deg, camera 1's configured FOV
CAMERA = 1
TARGETS = ("single_target", "other_target")
HALF_SIZE = (0.24, 0.27, 0.08)    # a Mavic-sized collision box
PID = "eo_tracking.pid:TrackingPid"
EXAMPLE = "eo_tracking.example_controller:ProportionalController"


@dataclass
class Faults:
    duration_s: float = 40.0
    seed: int = 3
    # tracker geometry
    fov_used_deg: float | None = None       # FOV the tracker converts pixels with
    axis_scale_y: float = 1.0               # extra factor on the vertical focal length
    bias_px: tuple[float, float] = (0.0, 0.0)
    sign_flip_x: bool = False
    noise_px: float = 0.3
    # identity
    follow: str = "single_target"
    track_scenery: bool = False             # the tracker locks onto a fixed point 200 m ahead
    switch_to: str | None = None
    switch_every_s: float = 0.0             # with switch_to: alternate targets this often
    # timing
    capture_offset_ns: int = 0
    fov_claim_offset_rad: float = 0.0
    stale_metadata: tuple[float, float] | None = None   # (start, end) s of a zoom
    latency_s: float = 0.03
    lag_frames: int = 0
    # feedforward
    ff: str = "ok"                          # ok | rad_as_deg | px | sign
    ff_scale: float = 1.0
    ff_lag_frames: int = 0
    ff_camera_rotation: float = 0.0
    refuse_every: int = 0
    undecodable_every: int = 0
    gyro_enabled: bool = True
    gyro_toggle_s: float = 0.0
    # controller
    controller: str = "pid"                 # pid | example
    pid: dict[str, Any] = field(default_factory=dict)
    controller_sign: float = 1.0
    controller_error_every_s: float = 0.0
    controller_age_error_s: float = 0.0     # the controller propagates from a wrong capture time
    call_ns: int = 25_000
    # operator: a MANUAL slew first (the tracker keeps reporting, the tower ignores it),
    # so the camera rotates independently of the target; then automatic authority.
    manual_slew_s: float = 6.0
    initial_offset_deg: tuple[float, float] = (2.0, 1.0)
    # motors
    motor_tau_s: float = 0.0
    motor_gain: float = 1.0
    motor_extra_delay_steps: int = 0
    motor_max_rate: tuple[float, float] | None = None
    # simulator
    gyro_scale: float = 1.0
    gyro_bias_rad_s: float = 0.0
    encoder_offset_rad: float = 0.0
    # target motion
    target_speed: float = 1.0
    # vehicle: (amplitude rad, Hz) of a yaw sway of the base under the tower
    base_sway: tuple[float, float] | None = None
    # recording
    incomplete: bool = False


def target_position(name: str, t: float, speed: float) -> np.ndarray:
    s = speed
    base = np.array([35 + 3*math.sin(0.13*s*t), 12*math.sin(0.3*s*t), 9 + 2*math.sin(0.21*s*t)])
    if name == "other_target":
        base = base + np.array([3.0, 5.0 + 2*math.sin(0.17*t), 2.0])
    return base


class _Head:
    """Sensor-head world pose from joint angles (the vehicle is at the origin)."""

    def __init__(self, tree: FrameTree) -> None:
        chain, current = [], "sensor_head"
        while current != "vehicle":
            chain.append(current)
            current = tree.frames[current]["parent"]
        self.links = [(tree.static(name), tree.frames[name].get("joint_axis"), name)
                      for name in reversed(chain)]

    def pose(self, pan: float, tilt: float) -> tuple[np.ndarray, np.ndarray]:
        p, R = np.zeros(3), np.eye(3)
        for (t, s), axis, name in self.links:
            p, R = p + R @ t, R @ s
            if axis is not None:
                R = R @ axis_angle_matrix(axis, {"pan": pan, "tilt": tilt}[name])
        return p, R


def _identity(tree_frames, controller_name, settings, controller, tracking, motors, step_s):
    model, error = describe_loop_model(controller)
    return {
        "example": "synthetic", "results_dir": "synthetic", "timing_profile": "baseline_25fps",
        "step_s": step_s, "controller": controller_name, "controller_settings": dict(settings),
        "loop_model": model, "loop_model_error": error, "tracking_config": asdict(tracking),
        "camera_models": {str(c): {"camera_id": c, "width_px": WIDTH, "height_px": HEIGHT} for c in (1, 2, 3)},
        "motors": {axis: {"min_rate_rad_s": -m, "max_rate_rad_s": m} for axis, m in zip(("pan", "tilt"), motors)},
        "joint_limits": {"pan": {"axis": "pan", "min_rad": -1e9, "max_rad": 1e9},
                         "tilt": {"axis": "tilt", "min_rad": -1.0472, "max_rad": 1.0472}},
        "sensor_geometry": {"version": 1, "frames": tree_frames},
        "truth_timing_rule": "target_row_k-1_pose_row_k",
    }


def _controller(f: Faults, tracking, motors):
    if f.controller == "pid":
        settings = json.loads((ROOT/"config/controllers/pid.json").read_text(encoding="utf-8"))
        settings.update(f.pid)
        from eo_tracking.pid import TrackingPid as cls
        name = PID
    else:
        settings = json.loads((ROOT/"config/controllers/example_proportional.json").read_text(encoding="utf-8"))
        from eo_tracking.example_controller import ProportionalController as cls
        name = EXAMPLE
    if f.controller_age_error_s:
        shift = round(f.controller_age_error_s*1e9)
        base = cls

        class WrongAge(base):     # a controller bug: propagates from a wrong capture time
            def update(self, inp):
                moved = SimpleNamespace(**{**vars(inp.measurement),
                                           "sim_time_ns": inp.measurement.sim_time_ns - shift})
                return super().update(SimpleNamespace(**{**vars(inp), "measurement": moved}))
        cls = WrongAge
    cameras = MappingProxyType({c: CameraModel(c, WIDTH, HEIGHT) for c in (1, 2, 3)})
    setup = ControllerSetup(MappingProxyType(settings), tracking, STEP, cameras, motors)
    return name, settings, cls(setup), cameras


def build_run(directory: Path, faults: Faults | None = None) -> Path:
    """Simulate and write a run; returns the run directory."""
    f = faults or Faults()
    rng = np.random.default_rng(f.seed)
    run = Path(directory)
    debug = run/"operator"/"tracking_debug"
    debug.mkdir(parents=True)
    from eo_runtime.geometry import load_tower_geometry
    frames_list = [asdict(frame) for frame in load_tower_geometry(ROOT).frames]
    tree = FrameTree({frame["name"]: frame for frame in frames_list})
    head = _Head(tree)
    mount = camera_mounts(tree)[CAMERA]
    tracking = load_tracking_config(ROOT)
    motors = f.motor_max_rate or (2.0944, 1.5708)
    name, settings, controller, cameras = _controller(f, tracking, motors)
    diag_fields = tuple(controller.DIAGNOSTIC_FIELDS)

    # Writers: the recorder's own columns and format specs.
    bounds = {"capacity": 1_000_000, "join_timeout_s": 10.0}
    step_fields, step_formats = _columns(STEP_COLUMNS)
    step_fields += [f"ctl_{n}" for n in diag_fields]
    step_formats += [".9g"]*len(diag_fields)
    logs = {"steps": RecordLog(debug/"steps.csv", step_fields, step_formats, **bounds),
            "packets": RecordLog(debug/"packets.csv", *_columns(PACKET_COLUMNS), **bounds),
            "frames": RecordLog(debug/"frames.csv", *_columns(FRAME_COLUMNS), **bounds),
            "frame_metadata": RecordLog(debug/"frame_metadata.csv", *_columns(FRAME_METADATA_COLUMNS), **bounds)}
    fields, formats = truth_layout(["vehicle", "sensor_head"], list(TARGETS), [], [])
    truth_log = RecordLog(run/"ground_truth.csv", fields, formats, **bounds)

    n_steps = int(round(f.duration_s/STEP))
    # Initial pointing: off the followed target by initial_offset_deg (pan, tilt).
    p0 = target_position(f.follow, 0.0, f.target_speed)
    hp, _ = head.pose(0.0, 0.0)
    rel = p0 - hp
    pan = math.atan2(rel[1], rel[0]) + math.radians(f.initial_offset_deg[0])
    tilt = -math.atan2(rel[2], math.hypot(rel[0], rel[1])) + math.radians(f.initial_offset_deg[1])
    def vehicle_rotation(time):
        if not f.base_sway:
            return np.eye(3)
        a = f.base_sway[0]*math.sin(2*math.pi*f.base_sway[1]*time)
        return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])

    def head_pose(time):
        p_, r_ = head.pose(pan, tilt)
        v_ = vehicle_rotation(time)
        return v_ @ p_, v_ @ r_

    head_rows = [head_pose(0.0)]
    target_rows = {t: [target_position(t, 0.0, f.target_speed)] for t in TARGETS}

    def member_state(t_name, time):
        p = target_position(t_name, time, f.target_speed)
        v = (target_position(t_name, time + 1e-3, f.target_speed) - p)/1e-3
        return SimpleNamespace(position_m=tuple(p), yaw_rad=math.atan2(v[1], v[0]), pitch_rad=0.0, bank_rad=0.0,
                               speed_m_s=float(np.linalg.norm(v)))

    identity = np.eye(3).ravel().tolist()

    def truth_row(r, time):
        hp_, hr_ = head_rows[r]
        truth_log.append(truth_values(time, [([0.0, 0.0, 0.0], vehicle_rotation(time).ravel().tolist()),
                                             (list(hp_), hr_.ravel().tolist())],
                                      [member_state(t, time) for t in TARGETS], [], []))
    truth_row(0, 0.0)

    vfov = 2*math.atan(HEIGHT/WIDTH*math.tan(FOV/2))
    f_true = WIDTH/(2*math.tan(FOV/2))
    f_track = WIDTH/(2*math.tan(math.radians(f.fov_used_deg)/2)) if f.fov_used_deg else f_true
    commanded_hist = [(0.0, 0.0)]
    measured = [0.0, 0.0]
    gyro_hist: list[GyroPoint] = []
    pending: list[dict] = []
    frame_seq = 0
    packet_seq = 1000
    held = None
    mode, reason = "MANUAL", "waiting for target acquisition"
    pan_prev_enc = pan + f.encoder_offset_rad
    tilt_prev_enc = tilt
    controller_errors = 0
    reports: list[dict] = []          # per frame: what the tracker saw (for lag faults)
    undecodable = 0

    def bearing(point, hp_, hr_):
        cam = hp_ + hr_ @ mount.translation
        d = (hr_ @ mount.rotation).T @ (point - cam)
        return math.atan2(-d[1], d[0]), math.atan2(-d[2], d[0]), d[0] > 0

    for i in range(n_steps):
        now = (i + 1)*STEP
        r = i + 1
        resets: list[ResetEvent] = []
        # Motors: the previous step's setpoint (plus any extra delay) through a first-order lag.
        source = commanded_hist[max(0, len(commanded_hist) - 1 - f.motor_extra_delay_steps)]
        a = math.exp(-STEP/f.motor_tau_s) if f.motor_tau_s > 0 else 0.0
        measured = [max(-m, min(m, a*y + (1 - a)*f.motor_gain*c)) for y, c, m in zip(measured, source, motors)]
        pan += measured[0]*STEP
        tilt += measured[1]*STEP
        head_rows.append(head_pose(now))
        for t in TARGETS:
            target_rows[t].append(target_position(t, now, f.target_speed))
        truth_row(r, now)
        hp_, hr_ = head_rows[r]
        omega = rotation_vector((head_rows[r - 1][1].T @ hr_)[None])[0]/STEP
        _, imu = tree.relative("payload_imu", "sensor_head")
        rate = imu.T @ omega
        gyro_rate = tuple(f.gyro_scale*rate + f.gyro_bias_rad_s + rng.normal(0, 2e-4, 3))
        gyro_hist.append(GyroPoint(i, round(now*1e9), gyro_rate))
        del gyro_hist[:-64]
        pan_enc, tilt_enc = pan + f.encoder_offset_rad, tilt
        joint_rates = ((pan_enc - pan_prev_enc)/STEP, (tilt_enc - tilt_prev_enc)/STEP)
        pan_prev_enc, tilt_prev_enc = pan_enc, tilt_enc

        # Camera frame and the tracker's report of it.
        if r % FRAME_STEPS == 0:
            frame_seq += 1
            capture_ns = round(now*1e9)
            stale = f.stale_metadata is not None and f.stale_metadata[0] <= now < f.stale_metadata[1]
            meta_fov = FOV*1.05 if stale else FOV
            logs["frames"].append((CAMERA, frame_seq, capture_ns, FOV))
            logs["frame_metadata"].append((CAMERA, frame_seq, capture_ns, meta_fov))
            followed = f.follow
            if f.switch_to and f.switch_every_s and int(now // f.switch_every_s) % 2 == 1:
                followed = f.switch_to
            point = target_rows[followed][r - 1]
            if f.track_scenery:
                hp0_, hr0_ = head_rows[0]
                point = hp0_ + hr0_ @ mount.translation + (hr0_ @ mount.rotation) @ np.array([200.0, 0.0, 0.0])
            ax, ay, front = bearing(point, hp_, hr_)
            # Line-of-sight rate over the last frame interval, camera rotation removed.
            hp0, hr0 = head_rows[r - FRAME_STEPS]
            before = target_rows[followed][max(r - 1 - FRAME_STEPS, 0)]
            cam0 = hp0 + hr0 @ mount.translation
            d_before = (hr_ @ mount.rotation).T @ (before - cam0)
            ax0, ay0 = math.atan2(-d_before[1], d_before[0]), math.atan2(-d_before[2], d_before[0])
            los = (math.degrees(ax - ax0)/(FRAME_STEPS*STEP), math.degrees(ay - ay0)/(FRAME_STEPS*STEP))
            w_cam = rotation_vector(((hr0 @ mount.rotation).T @ (hr_ @ mount.rotation))[None])[0]/(FRAME_STEPS*STEP)
            ray = np.array([1.0, -math.tan(ax), -math.tan(ay)])
            dr = -np.cross(w_cam, ray)
            rot = (math.degrees((ray[1]*dr[0] - ray[0]*dr[1])/(ray[0]**2 + ray[1]**2)),
                   math.degrees((ray[2]*dr[0] - ray[0]*dr[2])/(ray[0]**2 + ray[2]**2)))
            u_px = f_true*math.tan(ax) + f.bias_px[0] + rng.normal(0, f.noise_px)
            v_px = f_true*math.tan(ay) + f.bias_px[1] + rng.normal(0, f.noise_px)
            f_x = WIDTH/(2*math.tan(meta_fov/2)) if stale else f_track
            f_y = f_x/f.axis_scale_y
            rep_x, rep_y = math.degrees(math.atan(u_px/f_x)), math.degrees(math.atan(v_px/f_y))
            if f.sign_flip_x:
                rep_x = -rep_x
            reports.append({"x": rep_x, "y": rep_y, "los": los, "rot": rot})
            if f.lag_frames:
                old = reports[max(0, len(reports) - 1 - f.lag_frames)]
                rep_x, rep_y = old["x"], old["y"]
            ff_src = reports[max(0, len(reports) - 1 - f.ff_lag_frames)]
            ff = np.array(ff_src["los"]) + f.ff_camera_rotation*np.array(ff_src["rot"])
            if f.ff == "rad_as_deg":
                ff = np.radians(ff)
            elif f.ff == "px":
                ff = np.radians(ff)*f_true
            elif f.ff == "sign":
                ff = -ff
            ff = ff*f.ff_scale
            visible = front and abs(ax) < FOV/2*0.95 and abs(ay) < vfov/2*0.95
            gyro_flag = f.gyro_enabled
            if f.gyro_toggle_s:
                gyro_flag = int(now // f.gyro_toggle_s) % 2 == 0
            packet_seq += 1
            if f.undecodable_every and frame_seq % f.undecodable_every == 0:
                undecodable += 1
            else:
                pending.append({"due": now + f.latency_s, "seq": packet_seq, "frame_seq": frame_seq,
                                "capture_ns": capture_ns + f.capture_offset_ns, "camera_id": CAMERA,
                                "fov": (meta_fov if stale else FOV) + f.fov_claim_offset_rad,
                                "valid": int(visible), "ff_valid": int(len(reports) > 1 and visible),
                                "gyro": int(gyro_flag), "x": rep_x if visible else 0.0,
                                "y": rep_y if visible else 0.0, "ffx": float(ff[0]) if visible else 0.0,
                                "ffy": float(ff[1]) if visible else 0.0})

        # Packets the tower handles this step.
        due = [p for p in pending if p["due"] <= now + 1e-9]
        pending = [p for p in pending if p["due"] > now + 1e-9]
        manual = now < f.manual_slew_s
        for p in due:
            refused = f.refuse_every and p["seq"] % f.refuse_every == 0
            if refused:
                outcome, why = "refused", "stale measurement"
            elif manual:
                outcome, why = "ignored_manual", "operator holds manual authority"
            elif not p["valid"]:
                outcome, why = "cleared", "target cleared or lost"
                if held is not None:
                    resets.append(ResetEvent.STOPPED)
                    controller.reset(ResetEvent.STOPPED)
                held, mode, reason = None, "MANUAL", "target cleared or lost"
            else:
                outcome, why = "applied", None
                if held is None or held.gyro_enabled != p["gyro"]:
                    resets.append(ResetEvent.NEW_SOURCE)
                    controller.reset(ResetEvent.NEW_SOURCE)
                held = SimpleNamespace(seq=p["seq"], sim_time_ns=p["capture_ns"], camera_id=p["camera_id"],
                                       horizontal_fov_rad=p["fov"], position_error_x=p["x"],
                                       position_error_y=p["y"], speed_feedforward_x=p["ffx"],
                                       speed_feedforward_y=p["ffy"], feedforward_valid=bool(p["ff_valid"]),
                                       gyro_enabled=bool(p["gyro"]), received_s=now)
                mode, reason = "TRACKER", "tracker measurement valid"
            logs["packets"].append((now, "measurement", p["seq"], p["frame_seq"], p["capture_ns"], p["camera_id"],
                                    p["fov"], p["valid"], p["ff_valid"], p["gyro"], p["x"], p["y"], p["ffx"],
                                    p["ffy"], outcome, why))

        # Expiry and the controller.
        output, call_ns, diagnostics = None, None, None
        if held is not None and now - held.sim_time_ns/1e9 > tracking.max_measurement_age_s:
            held = None
            resets.append(ResetEvent.EXPIRED)
            controller.reset(ResetEvent.EXPIRED)
            reason = "tracker data expired"
        if mode == "TRACKER" and held is not None:
            failing = (f.controller_error_every_s and int(now/STEP) % int(round(f.controller_error_every_s/STEP)) == 0)
            if failing:
                controller_errors += 1
                held, mode, reason = None, "MANUAL", "track controller update failed"
                resets.append(ResetEvent.STOPPED)
                controller.reset(ResetEvent.STOPPED)
            else:
                inp = SimpleNamespace(now_s=now, dt_s=STEP, measurement=held, joint_positions_rad=(pan_enc, tilt_enc),
                                      joint_rates_rad_s=joint_rates, gyro=list(gyro_hist),
                                      desired_angles_rad=(0.0, 0.0), camera=cameras[CAMERA],
                                      limit_shape=lambda rates: rates)
                rates = controller.update(inp)
                output = tuple(f.controller_sign*v for v in rates)
                call_ns = f.call_ns + int(rng.integers(0, 5000))
                if diag_fields:
                    diagnostics = tuple(controller.diagnostics())
        if manual:   # the operator's slew: independent camera rotation
            slew = (0.15*math.sin(2*math.pi*0.5*now), 0.08*math.sin(2*math.pi*0.35*now))
            command = tuple(max(-m, min(m, v)) for v, m in zip(slew, motors))
            reason = "operator holds manual authority"
        else:
            command = (0.0, 0.0) if output is None else tuple(max(-m, min(m, v)) for v, m in zip(output, motors))
        commanded_hist.append(command)
        del commanded_hist[:-16]
        m_ = held
        measurement = (None,)*5 if m_ is None else (m_.seq, m_.sim_time_ns, now - m_.sim_time_ns/1e9,
                                                     m_.camera_id, m_.horizontal_fov_rad)
        logs["steps"].append((i, now, mode, reason, *measurement, pan_enc, tilt_enc, *joint_rates,
                              *(output or (None, None)), *command, *measured, *gyro_hist[-1].angular_rate_rad_s,
                              0.0, 0.0, call_ns, resets or None,
                              *(diagnostics or (None,)*len(diag_fields))))

    recorders = {name: log.close() for name, log in logs.items()}
    truth_stats = truth_log.close()
    if f.incomplete:
        recorders["steps"] = {**recorders["steps"], "dropped": 3, "complete": False}
    stats = {"recorders": recorders, "complete": all(s["complete"] for s in recorders.values()),
             "diagnostic_length_mismatches": 0, "diagnostic_errors": 0}
    document = {**_identity(frames_list, name, settings, controller, tracking, motors, STEP),
                "debug_tracking": True, "diagnostic_fields": list(diag_fields),
                "files": {k: {"file": v.path.name, "fields": list(v.fields)} for k, v in logs.items()},
                "recording": stats}
    (debug/"run.json").write_text(json.dumps(document, indent=2, default=str) + "\n", encoding="utf-8")
    (run/"run.json").write_text(json.dumps({"example": "synthetic", "debug_tracking": True, "truth": True}) + "\n",
                                encoding="utf-8")
    records = [{"id": t, "class": "fleet", "pose": te.POSE_YAW_PITCH_BANK, "type": "Mavic2Pro",
                "source": "collision", "bounds_min_m": [-h for h in HALF_SIZE], "bounds_max_m": list(HALF_SIZE)}
               for t in TARGETS]
    te.write_truth_targets(run/te.FILE_NAME, records)
    (run/"scene_summary.txt").write_text(f"EO example: synthetic\nground_truth_rows: {truth_stats['rows_written']}\n"
                                         f"ground_truth_complete: {str(truth_stats['complete']).lower()}\n",
                                         encoding="utf-8")
    (run/"operator"/"operator_summary.json").write_text(json.dumps(
        {"operator": {"controller_errors": controller_errors, "controller_output_refused": 0}}) + "\n", encoding="utf-8")
    with (run/"operator"/"diagnostics.csv").open("w", encoding="utf-8") as handle:
        handle.write("sim_time_s,stream,event,seq,detail\n")
        for k in range(undecodable):
            handle.write(f"{k*0.2:.6f},command_channel,network_command_rejected,,bad_crc: declared 0x1, computed 0x2\n")
    return run


def read_report_data(report: Path) -> dict:
    """The JSON a report.html embeds ({"findings": ..., "charts": ...})."""
    import re
    text = Path(report).read_text(encoding="utf-8")
    match = re.search(r'<script type="application/json" id="report-data">(.*?)</script>', text, re.S)
    if match is None:
        raise ValueError(f"{report} has no embedded report data")
    return json.loads(match.group(1))


def with_faults(**changes) -> Faults:
    return replace(Faults(), **changes)
