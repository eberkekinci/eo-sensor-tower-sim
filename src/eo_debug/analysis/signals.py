"""Joined time series for the user's own analysis.

signals.csv: one row per tower step (steps.csv) with the tracked target's true
error next to what the tower saw and did. measurements.csv: one row per tracker
measurement packet with its frame, FOVs, association and true bearing. Empty
fields mean "none" (no truth, no held measurement, controller not called).
"""
from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Any

import numpy as np

from .checks import Context, held_measurements, step_truth

SIGNAL_FIELDS = (
    "step_index", "sim_time_s", "mode", "tracked_target", "camera_id",
    "true_error_x_deg", "true_error_y_deg", "true_error_x_px", "true_error_y_px", "true_range_m",
    "held_error_x_deg", "held_error_y_deg", "controller_error_x_deg", "controller_error_y_deg",
    "measurement_age_s", "pan_rad", "tilt_rad",
    "controller_pan_rate_rad_s", "controller_tilt_rate_rad_s",
    "commanded_pan_rate_rad_s", "commanded_tilt_rate_rad_s",
    "measured_pan_rate_rad_s", "measured_tilt_rate_rad_s",
)
MEASUREMENT_FIELDS = (
    "received_s", "seq", "camera_id", "frame_seq", "claimed_capture_ns", "frame_capture_ns",
    "claimed_fov_deg", "actual_fov_deg", "metadata_fov_deg", "outcome", "usable",
    "reported_x_deg", "reported_y_deg", "feedforward_x_deg_s", "feedforward_y_deg_s",
    "assigned_target", "true_x_deg", "true_y_deg", "true_range_m",
)


def _cell(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, (str, np.str_)):
        return str(value)
    if isinstance(value, (bool, np.bool_)):
        return "1" if value else "0"
    f = float(value)
    if not math.isfinite(f):
        return ""
    if f.is_integer() and abs(f) < 2**53:   # sequence numbers and nanoseconds stay exact
        return str(int(f))
    return f"{f:.9g}"


def _write(path: Path, fields, columns) -> int:
    temporary = path.with_suffix(".csv.tmp")
    n = len(columns[0]) if columns else 0
    with temporary.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(fields)
        for i in range(n):
            writer.writerow([_cell(c[i]) for c in columns])
    temporary.replace(path)
    return n


def write_signals(directory: Path, ctx: Context) -> dict[str, int]:
    run, steps = ctx.run, ctx.run.steps
    n = steps.rows
    nan = np.full(n, np.nan)
    truth = step_truth(ctx) or {}
    held = held_measurements(ctx)
    tracked = ctx.association.tracked or ""
    desired_x = truth.get("desired_x", nan)
    desired_y = truth.get("desired_y", nan)
    pan = steps["ctl_error_pan"] if "ctl_error_pan" in steps else nan
    tilt = steps["ctl_error_tilt"] if "ctl_error_tilt" in steps else nan
    focal = truth.get("focal", nan)
    ex, ey = truth.get("ex", nan), truth.get("ey", nan)
    columns = [
        steps["step_index"], steps["sim_time_s"], steps["mode"],
        np.where(truth.get("valid", np.zeros(n, bool)), tracked, ""), steps["measurement_camera_id"],
        np.degrees(ex), np.degrees(ey), ex*focal, ey*focal, truth.get("range_m", nan),
        np.degrees(held["ax"] - desired_x), np.degrees(held["ay"] - desired_y),
        np.degrees(pan), np.degrees(tilt), steps["measurement_age_s"], steps["pan_rad"], steps["tilt_rad"],
        steps["controller_pan_rate_rad_s"], steps["controller_tilt_rate_rad_s"],
        steps["commanded_pan_rate_rad_s"], steps["commanded_tilt_rate_rad_s"],
        steps["measured_pan_rate_rad_s"], steps["measured_tilt_rate_rad_s"],
    ]
    rows_signals = _write(directory/"signals.csv", SIGNAL_FIELDS, columns)

    m, assoc = ctx.measurements, ctx.association
    k = len(m)
    assigned = np.array([assoc.candidates[a] if a >= 0 else ("none" if a == -1 else "")
                         for a in assoc.assigned], dtype=object) if k else np.array([], object)
    tx, ty, tr = np.full(k, np.nan), np.full(k, np.nan), np.full(k, np.nan)
    for i in range(k):   # the assigned target's truth, else the tracked target's
        target = assigned[i] if assigned[i] not in ("", "none") else assoc.tracked
        b = assoc.bearings.get(target) if target else None
        if b is not None and b.ok[i]:
            tx[i], ty[i], tr[i] = math.degrees(b.ax[i]), math.degrees(b.ay[i]), b.range_m[i]
    columns = [m.received_s, m.seq, m.camera_id, m.frame_seq, m.claimed_capture_ns, m.frame_capture_ns,
               np.degrees(m.claimed_fov_rad), np.degrees(m.actual_fov_rad), np.degrees(m.metadata_fov_rad),
               m.outcome, m.usable, m.ax_deg, m.ay_deg, m.ffx_deg_s, m.ffy_deg_s, assigned, tx, ty, tr]
    rows_measurements = _write(directory/"measurements.csv", MEASUREMENT_FIELDS, columns)
    return {"signals": rows_signals, "measurements": rows_measurements}
