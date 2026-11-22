"""Which truth target each tracker measurement refers to.

1. True bearings of every candidate target (measured timing rule, collision- or
   visual-box centre) in the measuring camera at the frame's capture step.
2. Pass 1: Viterbi over each continuous track (a gap longer than the tower's
   measurement age limit starts a new track): the state is the target, the cost
   the squared pixel distance between reported and true bearing normalised by
   the target's projected size, plus a switch cost for changing target.
3. A per-camera geometric correction (tan(reported) = k tan(true) + c per axis,
   robust fit on pass 1's dominant target) removes scale and bias faults, so a
   wrong FOV at the image edge is not mistaken for another target.
4. Pass 2 repeats Viterbi on corrected distances with a "none" state. A target's
   gate is its projected half-size plus a margin plus n sigma of the fitted noise;
   outside every gate the "none" state is cheaper ("nothing near").
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping

import numpy as np

from .estimators import robust_line
from .truth import Truth, true_bearings

NONE = -1


@dataclass
class Measurements:
    """Tracker measurement packets joined with frames and metadata."""
    index: np.ndarray            # row in packets.csv
    received_s: np.ndarray
    seq: np.ndarray
    frame_seq: np.ndarray
    claimed_capture_ns: np.ndarray
    camera_id: np.ndarray
    claimed_fov_rad: np.ndarray
    tracking_valid: np.ndarray
    feedforward_valid: np.ndarray
    gyro_enabled: np.ndarray
    ax_deg: np.ndarray
    ay_deg: np.ndarray
    ffx_deg_s: np.ndarray
    ffy_deg_s: np.ndarray
    outcome: np.ndarray
    reason: np.ndarray
    frame_known: np.ndarray      # (camera, frame_seq) is in frames.csv
    frame_capture_ns: np.ndarray # frames.csv capture time of that frame (NaN if unknown)
    actual_fov_rad: np.ndarray   # FOV the frame was rendered with
    metadata_fov_rad: np.ndarray # FOV the metadata sender reported (NaN: dropped before sending)
    capture_step: np.ndarray     # capture step used for truth (the frame's, else the claim's)
    usable: np.ndarray           # valid, decodable, handled measurements with a known frame

    def __len__(self) -> int:
        return int(self.index.size)


def join_measurements(run: Any) -> Measurements:
    p = run.packets
    kind = p["kind"] if "kind" in p else np.array([], object)
    rows = np.flatnonzero(kind == "measurement")

    def col(name):
        return p[name][rows]

    frames = {(int(c), int(s)): (float(n), float(f)) for c, s, n, f in zip(
        run.frames["camera_id"], run.frames["frame_seq"], run.frames["capture_ns"],
        run.frames["actual_fov_rad"])}
    metadata = {(int(c), int(s)): float(f) for c, s, f in zip(
        run.frame_metadata["camera_id"], run.frame_metadata["frame_seq"],
        run.frame_metadata["metadata_fov_rad"])}
    camera, frame_seq = col("camera_id"), col("frame_seq")
    keys = [(int(c), int(s)) if np.isfinite(c) and np.isfinite(s) else None
            for c, s in zip(camera, frame_seq)]
    known = np.array([k in frames for k in keys], bool)
    frame_capture = np.array([frames[k][0] if k in frames else np.nan for k in keys])
    actual = np.array([frames[k][1] if k in frames else np.nan for k in keys])
    meta = np.array([metadata.get(k, np.nan) if k is not None else np.nan for k in keys])
    claimed = col("capture_ns")
    capture_ns = np.where(known, frame_capture, claimed)
    step_ns = run.step_s * 1e9
    capture_step = np.where(np.isfinite(capture_ns), np.rint(capture_ns / step_ns), -1).astype(int)
    outcome = col("outcome")
    valid = col("tracking_valid") == 1
    handled = np.isin(outcome, ("applied", "ignored_manual", "controller_fault"))
    usable = valid & handled & known & np.isfinite(col("error_x_deg")) & np.isfinite(col("error_y_deg"))
    return Measurements(rows, col("received_s"), col("seq"), frame_seq, claimed, camera,
                        col("fov_rad"), col("tracking_valid"), col("feedforward_valid"),
                        col("gyro_enabled"), col("error_x_deg"), col("error_y_deg"),
                        col("feedforward_x_deg_s"), col("feedforward_y_deg_s"), outcome,
                        col("reason"), known, frame_capture, actual, meta, capture_step, usable)


@dataclass
class TargetBearings:
    target_id: str
    ax: np.ndarray        # rad, per measurement
    ay: np.ndarray
    range_m: np.ndarray
    ok: np.ndarray        # truth rows exist and the target is in front of the camera
    half_px: np.ndarray   # projected half-size (px) in the measuring camera


@dataclass
class Correction:
    """Per camera and axis: tan(reported) = k tan(true) + c."""
    k: dict[int, tuple[float, float]] = field(default_factory=dict)
    c: dict[int, tuple[float, float]] = field(default_factory=dict)
    sigma_px: dict[int, float] = field(default_factory=dict)
    rejected: dict[int, list[str]] = field(default_factory=dict)   # axes left uncorrected, and why


@dataclass
class Association:
    candidates: list[str]
    skipped_classes: dict[str, list[str]]
    bearings: dict[str, TargetBearings]
    assigned: np.ndarray            # per measurement: candidate index, NONE, or -2 (not usable)
    tracked: str | None             # the target the analysis compares against
    forced: bool
    dominant: str | None
    dominant_fraction: float
    nothing_near: np.ndarray        # usable measurements outside every gate
    switches: list[dict[str, Any]]
    correction: Correction
    segments: list[np.ndarray]      # measurement indices of each continuous track
    focal_px: np.ndarray            # actual focal length (px) per measurement

    def tracked_bearings(self) -> TargetBearings | None:
        return self.bearings.get(self.tracked) if self.tracked else None


def _segments(m: Measurements, gap_s: float) -> list[np.ndarray]:
    use = np.flatnonzero(m.usable)
    if use.size == 0:
        return []
    order = use[np.argsort(m.received_s[use], kind="stable")]
    breaks = np.flatnonzero(np.diff(m.received_s[order]) > gap_s) + 1
    return [s for s in np.split(order, breaks) if s.size]


def _viterbi(costs: np.ndarray, switch: float) -> np.ndarray:
    """Minimum-cost state path; costs (n, states)."""
    n, states = costs.shape
    total = costs[0].copy()
    back = np.zeros((n, states), int)
    for i in range(1, n):
        stay = total
        best_other = np.min(total)
        argbest = int(np.argmin(total))
        move = best_other + switch
        choose_move = move < stay
        back[i] = np.where(choose_move, argbest, np.arange(states))
        total = np.where(choose_move, move, stay) + costs[i]
    path = np.empty(n, int)
    path[-1] = int(np.argmin(total))
    for i in range(n - 1, 0, -1):
        path[i - 1] = back[i, path[i]]
    return path


def _distances(m: Measurements, b: TargetBearings, focal: np.ndarray,
               correction: Correction | None) -> np.ndarray:
    tx, ty = np.tan(np.radians(m.ax_deg)), np.tan(np.radians(m.ay_deg))
    px, py = np.tan(b.ax), np.tan(b.ay)
    if correction is not None:
        cams = m.camera_id.astype(int)
        kx = np.array([correction.k.get(c, (1.0, 1.0))[0] for c in cams])
        ky = np.array([correction.k.get(c, (1.0, 1.0))[1] for c in cams])
        cx = np.array([correction.c.get(c, (0.0, 0.0))[0] for c in cams])
        cy = np.array([correction.c.get(c, (0.0, 0.0))[1] for c in cams])
        px, py = kx*px + cx, ky*py + cy
    d = focal * np.hypot(tx - px, ty - py)
    return np.where(b.ok, d, np.inf)


def associate(run: Any, m: Measurements, truth: Truth, mounts: Mapping[int, Any],
              config: Mapping[str, Any], forced_target: str | None = None) -> Association:
    a_cfg = config["association"]
    widths = np.array([run.camera_size(int(c))[0] if np.isfinite(c) else 640
                       for c in m.camera_id], float)
    fov = np.where(np.isfinite(m.actual_fov_rad), m.actual_fov_rad, m.claimed_fov_rad)
    focal = widths / (2*np.tan(fov/2))
    candidates, skipped = [], {}
    for target in truth.targets.values():
        if target.row_offset is None:
            skipped.setdefault(target.target_class, []).append(target.target_id)
        else:
            candidates.append(target.target_id)
    if forced_target is not None and forced_target not in truth.targets:
        raise ValueError(f"--target {forced_target}: no such truth target "
                         f"({', '.join(sorted(truth.targets)) or 'none'})")
    if forced_target is not None and forced_target not in candidates:
        raise ValueError(f"--target {forced_target}: its class has no measured truth timing rule")
    bearings: dict[str, TargetBearings] = {}
    steps = m.capture_step
    for target_id in candidates:
        target = truth.targets[target_id]
        ax = np.full(len(m), np.nan); ay = ax.copy(); rng = ax.copy()
        ok = np.zeros(len(m), bool)
        for camera_id in np.unique(m.camera_id[np.isfinite(m.camera_id)]).astype(int):
            sel = (m.camera_id == camera_id) & (steps >= 0)
            if camera_id not in mounts or not sel.any():
                continue
            tb = true_bearings(truth, mounts[camera_id], target, steps[sel])
            ax[sel], ay[sel], rng[sel] = tb["ax"], tb["ay"], tb["range_m"]
            ok[sel] = tb["valid"] & tb["in_front"]
        radius = target.radius() or 0.0
        half = np.where(ok, focal * radius / np.where(ok, rng, 1.0), np.nan)
        bearings[target_id] = TargetBearings(target_id, ax, ay, rng, ok, half)
    segments = _segments(m, float(run.recording["tracking_config"]["max_measurement_age_s"]))
    assigned = np.full(len(m), -2, int)
    correction = Correction()
    if not candidates or not segments:
        return Association(candidates, skipped, bearings, assigned, forced_target,
                           forced_target is not None, None, 0.0, np.zeros(len(m), bool), [],
                           correction, segments, focal)
    switch = float(a_cfg["switch_cost"])

    def run_pass(corr: Correction | None, with_none: bool) -> np.ndarray:
        result = np.full(len(m), -2, int)
        gate = None
        dist = np.stack([_distances(m, bearings[t], focal, corr) for t in candidates], axis=1)
        if with_none:
            sigma = np.array([corr.sigma_px.get(int(c), 0.0) if np.isfinite(c) else 0.0
                              for c in m.camera_id])
            halves = np.stack([bearings[t].half_px for t in candidates], axis=1)
            gate = np.nan_to_num(halves, nan=0.0) + a_cfg["gate_margin_px"] \
                + a_cfg["gate_sigma"]*sigma[:, None]
            cost = (dist / gate)**2
            cost = np.concatenate([cost, np.ones((len(m), 1))], axis=1)   # "none" at the gate edge
        else:
            scale = np.nan_to_num(np.stack([bearings[t].half_px for t in candidates], axis=1),
                                  nan=1.0) + a_cfg["gate_margin_px"]
            cost = (dist / scale)**2
        cost = np.where(np.isfinite(cost), cost, 1e12)
        for segment in segments:
            path = _viterbi(cost[segment], switch)
            if with_none:
                path = np.where(path == len(candidates), NONE, path)
            result[segment] = path
        return result

    first = run_pass(None, with_none=False)
    if forced_target is not None:
        reference = candidates.index(forced_target)
    else:
        counts = np.bincount(first[first >= 0], minlength=len(candidates))
        reference = int(np.argmax(counts))
    correction = fit_correction(m, bearings[candidates[reference]], first == reference, focal)
    assigned = run_pass(correction, with_none=True)
    usable = assigned != -2
    counts = np.bincount(assigned[assigned >= 0], minlength=len(candidates))
    dominant = candidates[int(np.argmax(counts))] if counts.sum() else None
    dominant_fraction = float(counts.max() / max(1, np.count_nonzero(usable))) if counts.sum() else 0.0
    nothing = usable & (assigned == NONE)
    switches = _switch_events(m, assigned, segments, candidates, int(a_cfg["min_switch_frames"]))
    tracked = forced_target if forced_target is not None else dominant
    return Association(candidates, skipped, bearings, assigned, tracked, forced_target is not None,
                       dominant, dominant_fraction, nothing, switches, correction, segments, focal)


#: A tracker geometry the correction may absorb: |k| = tan(FOV_used/2) / tan(FOV/2)
#: within these bounds (for a 70 deg camera, a used FOV of about 16 to 148 deg) and
#: significantly non-zero. Anything else is not a geometry fault but a tracker that
#: does not follow this target, which the correction must not hide.
K_PLAUSIBLE = (0.2, 5.0)
#: k is measurable only when the true bearing's spread (std, in tan) is at least
#: this many times the target's projected half-size: over a smaller spread the
#: tracker's point moving on the target looks like a scale error.
SCALE_SPREAD_FACTOR = 1.0


def fit_correction(m: Measurements, b: TargetBearings, mask: np.ndarray,
                   focal: np.ndarray) -> Correction:
    correction = Correction()
    for camera_id in np.unique(m.camera_id[mask & np.isfinite(m.camera_id)]).astype(int):
        sel = mask & (m.camera_id == camera_id) & b.ok
        if np.count_nonzero(sel) < 8:
            continue
        ks, cs, residual_px, notes = [], [], [], []
        f = float(np.median(focal[sel]))
        half = b.half_px[sel]/focal[sel]
        half_tan = float(np.nanmedian(half)) if np.any(np.isfinite(half)) else 0.0
        for axis, rep, true in (("x", m.ax_deg, b.ax), ("y", m.ay_deg, b.ay)):
            x, y = np.tan(true[sel]), np.tan(np.radians(rep[sel]))
            try:
                fit = robust_line(x, y)
                if float(np.std(x)) < SCALE_SPREAD_FACTOR*half_tan:   # k undetermined: bias only
                    fit = robust_line(x, y, fixed_slope=1.0)
                elif not (K_PLAUSIBLE[0] <= abs(fit.slope) <= K_PLAUSIBLE[1] and abs(fit.slope) > 3*fit.slope_se):
                    notes.append(f"{axis}: reported bearing does not follow the target (k = {fit.slope:.3g})")
                    ks.append(1.0); cs.append(0.0); residual_px.append(0.0)
                    continue
            except ValueError:
                ks.append(1.0); cs.append(0.0); residual_px.append(np.nan)
                continue
            ks.append(fit.slope); cs.append(fit.intercept)
            residual_px.append(fit.residual_std*f)
        correction.k[camera_id] = (ks[0], ks[1])
        correction.c[camera_id] = (cs[0], cs[1])
        correction.sigma_px[camera_id] = float(np.nanmax(residual_px)) if np.any(np.isfinite(residual_px)) else 0.0
        if notes:
            correction.rejected[camera_id] = notes
    return correction


def _switch_events(m: Measurements, assigned: np.ndarray, segments: list[np.ndarray],
                   candidates: list[str], persist: int) -> list[dict[str, Any]]:
    events = []
    for segment in segments:
        path = assigned[segment]
        last_target, last_index = None, None
        i = 0
        while i < path.size:
            state = path[i]
            if state < 0:
                i += 1
                continue
            j = i
            while j < path.size and path[j] == state:
                j += 1
            if last_target is not None and state != last_target and j - i >= persist:
                events.append({"received_s": float(m.received_s[segment[i]]),
                               "from": candidates[last_target], "to": candidates[state],
                               "frames_after": int(j - i)})
            if j - i >= persist or last_target is None:
                last_target = state
            i = j
    return events
