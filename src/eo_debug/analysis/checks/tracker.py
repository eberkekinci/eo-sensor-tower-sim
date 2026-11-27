"""Tracker link: geometry, identity, timing honesty, feedforward and input health.

Also emits simulator.metadata_fov_stale, which the FOV-honesty comparison finds.
"""
from __future__ import annotations

import math
from collections import Counter
from typing import Any

import numpy as np

from ..estimators import (block_bootstrap, least_squares, robust_least_squares, robust_line,
                          robust_scale)
from ..associate import SCALE_SPREAD_FACTOR
from ..truth import apparent_rate, camera_angular_rate, los_rates, rays_from_angles, true_bearings
from . import Context, r, time_window, wilson

DEG = math.pi / 180
FOV_TOLERANCE_RAD = 1e-9      # the recorders print FOV with 12 significant digits


def check(ctx: Context) -> None:
    m, assoc = ctx.measurements, ctx.association
    ctx.metrics["measurements"] = {
        "packets": int(len(m)), "usable": int(np.count_nonzero(m.usable)),
        "outcomes": dict(Counter(str(o) for o in m.outcome)),
    }
    input_health(ctx)
    timing_honesty(ctx)
    latency(ctx)
    refusals(ctx)
    if assoc.candidates and assoc.segments:
        identity(ctx)
    if assoc.tracked is None:
        ctx.skip("tracker geometry, lag and feedforward",
                 "no usable measurement could be associated with a truth target")
        return
    samples = geometry(ctx)
    if samples is not None:
        lag(ctx, samples)
    feedforward(ctx)


def input_health(ctx: Context) -> None:
    """Measurement coverage: the share of the measuring camera's frames, between its first
    and last valid measurement, that got a valid measurement (a metric, not a finding: a
    tracker may legitimately skip frames; dropped measurements show here)."""
    m = ctx.measurements
    valid = (m.tracking_valid == 1) & np.isfinite(m.camera_id) & np.isfinite(m.frame_seq)
    if not np.any(valid):
        return
    cameras, counts = np.unique(m.camera_id[valid].astype(int), return_counts=True)
    camera = int(cameras[np.argmax(counts)])
    seqs = np.unique(m.frame_seq[valid & (m.camera_id == camera)].astype(int))
    frames = ctx.run.frames
    span = (frames["camera_id"] == camera) & (frames["frame_seq"] >= seqs[0]) & (frames["frame_seq"] <= seqs[-1])
    total = int(np.count_nonzero(span))
    ctx.metrics["input_health"] = {"camera_id": camera, "frames": total, "measured_frames": int(seqs.size),
                                   "measurement_coverage": round(seqs.size / total, 4) if total else None}


# ------------------------------------------------------------------ samples
def tracked_samples(ctx: Context) -> np.ndarray:
    """Usable measurements assigned to the tracked target and inside its gate."""
    assoc = ctx.association
    if assoc.tracked is None:
        return np.zeros(len(ctx.measurements), bool)
    index = assoc.candidates.index(assoc.tracked)
    b = assoc.bearings[assoc.tracked]
    return (assoc.assigned == index) & b.ok


def _main_group(ctx: Context, mask: np.ndarray) -> tuple[np.ndarray, int, float] | None:
    """The (camera, actual FOV) group with the most samples."""
    m = ctx.measurements
    keys = Counter((int(c), round(float(f), 9)) for c, f in zip(m.camera_id[mask], m.actual_fov_rad[mask]))
    if not keys:
        return None
    (camera, fov), _ = keys.most_common(1)[0]
    group = mask & (m.camera_id == camera) & (np.abs(m.actual_fov_rad - fov) < 1e-9)
    return group, camera, fov


# ------------------------------------------------------------------ geometry
def geometry(ctx: Context) -> dict[str, Any] | None:
    m, assoc = ctx.measurements, ctx.association
    b = assoc.tracked_bearings()
    mask = tracked_samples(ctx)
    found = _main_group(ctx, mask)
    if found is None or np.count_nonzero(found[0]) < 8:
        ctx.skip("tracker geometry", "fewer than 8 measurements of the tracked target")
        return None
    group, camera, fov = found
    width, height = ctx.run.camera_size(camera)
    focal = width / (2*math.tan(fov/2))
    z = ctx.z
    # tan(reported) = k tan(true(t - L)) + c ~ k tan(true) - k L d/dt tan(true) + c: the
    # bearing rate as a second regressor keeps a reporting lag out of the scale k.
    run = ctx.run
    steps = m.capture_step[group]
    before = true_bearings(run.truth, ctx.mounts[camera], run.truth.targets[assoc.tracked], steps - 1)
    fits, lags = {}, {}
    for axis, rep, true, key in (("x", m.ax_deg, b.ax, "ax"), ("y", m.ay_deg, b.ay, "ay")):
        x = np.tan(true[group])
        rate = np.where(before["valid"], (x - np.tan(before[key]))/run.step_s, np.nan)
        y = np.tan(np.radians(rep[group]))
        fits[axis], lags[axis] = _scale_lag_fit(x, rate, y)
    # The scale k is only measurable when the true bearing spans much more than the
    # target's projected size: the tracker's point may sit anywhere on the target and
    # drift on it (box placement, attitude), which over a small span looks like a
    # scale error. Otherwise the axis is fitted for bias and noise only (k = 1).
    half = b.half_px[group] / focal
    half_tan = float(np.nanmedian(half)) if np.any(np.isfinite(half)) else 0.0
    determined, spreads = {}, {}
    for axis, rep, true in (("x", m.ax_deg, b.ax), ("y", m.ay_deg, b.ay)):
        spread = float(np.nanstd(np.tan(true[group])))
        spreads[axis] = spread
        determined[axis] = spread >= SCALE_SPREAD_FACTOR*half_tan
        if not determined[axis]:
            fits[axis] = robust_line(np.tan(true[group]), np.tan(np.radians(rep[group])), fixed_slope=1.0)
            lags[axis] = None
    ctx.shared["geometry_lags"] = lags
    for axis, rep, true in (("x", m.ax_deg, b.ax), ("y", m.ay_deg, b.ay)):
        ctx.chart(f"tracker_geometry_{axis}", time_s=m.received_s[group], true_tan=np.tan(true[group]),
                  reported_tan=np.tan(np.radians(rep[group])), k=fits[axis].slope, c=fits[axis].intercept,
                  focal_px=focal, camera_id=camera, actual_fov_deg=math.degrees(fov),
                  scale_determined=bool(determined[axis]))
    n = min(f.n for f in fits.values())
    groups = Counter((int(c), round(float(f), 6)) for c, f in zip(m.camera_id[mask], m.actual_fov_rad[mask]))
    base = {"camera_id": camera, "actual_fov_deg": r(math.degrees(fov)), "samples": n,
            "groups": {f"camera{c}_fov{math.degrees(f):.3f}deg": k for (c, f), k in groups.items()}}
    ctx.metrics["tracker_geometry"] = {
        **base,
        **{f"k_{a}": r(f.slope, 6) for a, f in fits.items()},
        **{f"k_{a}_se": r(f.slope_se, 3) for a, f in fits.items()},
        **{f"bias_{a}_px": r(f.intercept*focal) for a, f in fits.items()},
        **{f"noise_{a}_px": r(f.residual_std*focal) for a, f in fits.items()},
        "x_span_tan": r(fits["x"].x_span), "y_span_tan": r(fits["y"].x_span),
        "target_half_size_tan": r(half_tan), "true_spread_tan": {a: r(v) for a, v in spreads.items()},
        "scale_determined": determined,
    }
    for axis, ok in determined.items():
        if not ok:
            ctx.skip(f"tracker scale ({axis})",
                     f"the true {axis} bearing's spread (std {spreads[axis]:.4f} in tan) was less than "
                     f"{SCALE_SPREAD_FACTOR:g}x the target's projected half-size {half_tan:.4f}: the tracker "
                     "followed the target too closely to measure its bearing scale")
    charts = ["tracker_geometry_x", "tracker_geometry_y"]
    # Sign.
    flipped = []
    for axis, fit in fits.items():
        lo, hi = fit.slope_ci(z)
        if determined[axis] and fit.slope < 0:
            confidence = "high" if hi < 0 and fit.n >= ctx.min_samples else "medium"
            flipped.append(axis)
            ctx.add("tracker.sign_flip", ("problem", confidence),
                    f"The tracker reports the {axis} bearing with the wrong sign "
                    f"(reported = {fit.slope:.3f} x true).",
                    {**base, "axis": axis, "k": r(fit.slope, 5), "k_ci": r([lo, hi], 5)}, charts)
    # Scale (implied FOV) from the horizontal axis.
    kx = fits["x"]
    if "x" not in flipped and determined["x"]:
        used = 2*math.atan(kx.slope*math.tan(fov/2))
        ci = [2*math.atan(max(k, 1e-9)*math.tan(fov/2)) for k in kx.slope_ci(z)]
        error = math.degrees(used - fov)
        error_ci = (math.degrees(ci[0] - fov), math.degrees(ci[1] - fov))
        ctx.metrics["tracker_geometry"]["fov_used_deg"] = r(math.degrees(used), 6)
        ctx.chart("tracker_geometry_x", fov_used_deg=math.degrees(used))
        ctx.add("tracker.fov_scale",
                ctx.grade(error, error_ci, ctx.config["tracker"]["fov_error_deg"], n, two_sided=True),
                f"The tracker used about {math.degrees(used):.1f} deg horizontal FOV while camera "
                f"{camera} was at {math.degrees(fov):.1f} deg (bearings scaled by {kx.slope:.3f}).",
                {**base, "fov_used_deg": r(math.degrees(used), 5), "fov_used_ci_deg": r([math.degrees(c) for c in ci], 5),
                 "fov_error_deg": r(error), "k_x": r(kx.slope, 5), "k_x_ci": r(list(kx.slope_ci(z)), 5),
                 "loop_gain_factor": r(kx.slope)}, charts)
    # x/y scale mismatch.
    if not flipped and all(determined.values()):
        ky = fits["y"]
        ratio = ky.slope / kx.slope
        se = abs(ratio)*math.hypot(ky.slope_se/ky.slope, kx.slope_se/kx.slope)
        hints = {"image height used with the horizontal FOV (k_y = W/H)": width/height,
                 "image width used for the vertical axis (k_y = H/W)": height/width}
        hint = next((text for text, value in hints.items()
                     if abs(ratio - value) <= max(3*se, 0.01*value)), None)
        ctx.add("tracker.axis_scale_mismatch",
                ctx.grade(ratio - 1, (ratio - 1 - z*se, ratio - 1 + z*se),
                          ctx.config["tracker"]["axis_scale_mismatch"], n, two_sided=True),
                f"The tracker scales the vertical bearing {ratio:.3f}x the horizontal one"
                + (f": {hint}." if hint else f" (ratio hint: k_y/k_x = {ratio:.4f}, W/H = {width/height:.4f})."),
                {**base, "k_y_over_k_x": r(ratio, 5), "ratio_se": r(se, 3), "width_over_height": r(width/height, 5),
                 "hint": hint}, charts)
    # Bias, split into a pixel-constant part and a part that scales with 1/range.
    bias = bias_split(ctx, fits, group, focal, b)
    worst = max(("x", "y"), key=lambda a: abs(fits[a].intercept))
    fit = fits[worst]
    bias_px, bias_se = fit.intercept*focal, fit.intercept_se*focal
    ctx.add("tracker.bias",
            ctx.grade(bias_px, (bias_px - z*bias_se, bias_px + z*bias_se), ctx.config["tracker"]["bias_px"],
                      n, two_sided=True),
            f"The tracker's reported point is offset by a constant {bias_px:+.1f} px on {worst} "
            "(principal point or target-point definition, not the FOV).",
            {**base, "bias_x_px": r(fits['x'].intercept*focal), "bias_y_px": r(fits['y'].intercept*focal),
             "bias_ci_px": r([bias_px - z*bias_se, bias_px + z*bias_se]), "split": bias}, charts)
    # Noise.
    noise = max(f.residual_std for f in fits.values())*focal
    noise_ci = (noise*(1 - z/math.sqrt(2*n)), noise*(1 + z/math.sqrt(2*n)))
    ctx.add("tracker.noise", ctx.grade(noise, noise_ci, ctx.config["tracker"]["noise_px"], n),
            f"The tracker's reported point scatters by {noise:.1f} px (robust std) around the target.",
            {**base, "noise_x_px": r(fits['x'].residual_std*focal), "noise_y_px": r(fits['y'].residual_std*focal)},
            charts)
    if all(determined.values()):
        ctx.shared["k_tracker"] = (kx.slope, fits["y"].slope)
    ctx.shared["geometry_group"] = (camera, fov)
    return {"group": group, "camera": camera, "fov": fov, "focal": focal}


def _scale_lag_fit(x: np.ndarray, rate: np.ndarray, y: np.ndarray):
    """(LineFit of y = k x + c, lag (L, se) in s or None) from y = k x + b rate + c."""
    from ..estimators import LineFit
    usable = np.isfinite(x) & np.isfinite(rate) & np.isfinite(y)
    if np.count_nonzero(usable) >= 8 and np.std(rate[usable]) > 0:
        fit = robust_least_squares([x, np.where(usable, rate, np.nan), np.ones_like(x)], y)
        k, b_rate, c = fit.coefficients
        k_se, b_se, c_se = fit.se
        keep = np.isfinite(x) & np.isfinite(rate) & np.isfinite(y)
        lo, hi = np.percentile(x[keep], [5, 95])
        line = LineFit(float(k), float(c), float(k_se), float(c_se), fit.scale, fit.n, float(hi - lo),
                       fit.weights)       # per input sample: aligned with x
        lag = (float(-b_rate/k), float(b_se/abs(k))) if k != 0 else None
        return line, lag
    return robust_line(x, y), None


def bias_split(ctx: Context, fits, group, focal, b) -> dict[str, Any]:
    """residual_px = b_px + s_m * f / range per axis, when f/range varies enough."""
    m = ctx.measurements
    out = {}
    inverse = focal / b.range_m[group]
    spread = float(np.std(inverse) / np.mean(inverse)) if inverse.size else 0.0
    for axis, rep, true in (("x", m.ax_deg, b.ax), ("y", m.ay_deg, b.ay)):
        fit = fits[axis]
        residual = focal*(np.tan(np.radians(rep[group])) - fit.slope*np.tan(true[group]))/fit.slope
        keep = fit.weights > 0
        if spread < 0.2 or np.count_nonzero(keep) < ctx.min_samples:
            out[axis] = {"separable": False, "reason": f"f/range varies by {spread:.0%} (needs 20 %)"}
            continue
        coefficients, se, _ = least_squares([np.ones(np.count_nonzero(keep)), inverse[keep]], residual[keep])
        out[axis] = {"separable": True, "pixel_constant_px": r(coefficients[0]), "pixel_constant_se_px": r(se[0], 3),
                     "target_point_offset_m": r(coefficients[1]), "target_point_offset_se_m": r(se[1], 3)}
    return out


# ------------------------------------------------------------------ identity
def identity(ctx: Context) -> None:
    m, assoc = ctx.measurements, ctx.association
    usable = assoc.assigned != -2
    n = int(np.count_nonzero(usable))
    counts = {t: int(np.count_nonzero(assoc.assigned == i)) for i, t in enumerate(assoc.candidates)}
    nothing = int(np.count_nonzero(assoc.nothing_near))
    ctx.metrics["association"] = {
        "tracked": assoc.tracked, "forced": assoc.forced, "dominant": assoc.dominant,
        "dominant_fraction": r(assoc.dominant_fraction), "by_target": counts,
        "nothing_near": nothing, "usable": n, "switches": len(assoc.switches),
        "untracked_targets": list(ctx.run.truth.untracked_targets),
        "skipped_classes": assoc.skipped_classes,
        "correction": {str(c): {"k": r(list(assoc.correction.k[c]), 5), "c": r(list(assoc.correction.c[c]), 5),
                                "sigma_px": r(assoc.correction.sigma_px.get(c)),
                                "not_applied": assoc.correction.rejected.get(c)}
                       for c in assoc.correction.k}}
    charts = ["association_timeline"]
    z = ctx.z
    untracked = ctx.run.truth.untracked_targets or [t for ts in assoc.skipped_classes.values() for t in ts]
    if assoc.forced and assoc.dominant != assoc.tracked:
        share = counts.get(assoc.tracked, 0) / max(n, 1)
        ctx.add("tracker.wrong_target", ("problem", "high" if n >= ctx.min_samples else "medium"),
                f"The tracker followed {assoc.dominant} for {assoc.dominant_fraction:.0%} of its reports, "
                f"not the requested {assoc.tracked} ({share:.0%}).",
                {"requested": assoc.tracked, "followed": assoc.dominant, "by_target": counts, "usable": n},
                charts)
    fraction = nothing / max(n, 1)
    graded = ctx.grade(fraction, wilson(nothing, n, z), ctx.config["association"]["nothing_near_fraction"], n)
    if graded is not None and untracked:
        graded = (graded[0], "low")       # it may be following something truth does not record
    nearest = _nearest_target(ctx, assoc.nothing_near)
    ctx.add("tracker.wrong_target", graded,
            f"For {fraction:.0%} of its reports the tracker pointed at no truth target "
            "(outside every target's gate after the geometric correction)"
            + (f"; the nearest, {nearest['target']}, was a median {nearest['median_deg']:.1f} deg "
               f"({nearest['median_px']:.0f} px) away." if nearest else "."),
            {"nothing_near": nothing, "usable": n, "nearest": nearest,
             "untracked_or_unmeasured_targets": untracked,
             "time_window_s": time_window(m.received_s[assoc.nothing_near])}, charts)
    if assoc.switches:
        many = len(assoc.switches) > 3
        ctx.add("tracker.target_switch", ("problem" if many else "warning", "high" if not untracked else "medium"),
                f"The tracker switched targets {len(assoc.switches)} time(s) during continuous tracks "
                f"(first at {assoc.switches[0]['received_s']:.2f} s: {assoc.switches[0]['from']} to "
                f"{assoc.switches[0]['to']}).",
                {"switches": assoc.switches[:20], "count": len(assoc.switches),
                 "time_window_s": time_window([assoc.switches[0]["received_s"]], pad_s=1.0)}, charts)


def _nearest_target(ctx: Context, mask: np.ndarray) -> dict[str, Any] | None:
    """For reports near no target: the target most often nearest, and its median distance."""
    m, assoc = ctx.measurements, ctx.association
    if not np.any(mask) or not assoc.bearings:
        return None
    rows = np.flatnonzero(mask)
    names = list(assoc.bearings)
    angle = np.full((rows.size, len(names)), np.inf)
    for j, name in enumerate(names):
        b = assoc.bearings[name]
        d = np.hypot(np.radians(m.ax_deg[rows]) - b.ax[rows], np.radians(m.ay_deg[rows]) - b.ay[rows])
        angle[:, j] = np.where(b.ok[rows], d, np.inf)
    best = np.argmin(angle, axis=1)
    finite = np.isfinite(angle[np.arange(rows.size), best])
    if not finite.any():
        return None
    j = int(np.bincount(best[finite]).argmax())
    pick = finite & (best == j)
    distance = angle[pick, j]
    return {"target": names[j], "median_deg": r(float(np.degrees(np.median(distance)))),
            "median_px": r(float(np.median(distance*assoc.focal_px[rows][pick]))), "reports": int(pick.sum())}


# ------------------------------------------------------------------ timing
def timing_honesty(ctx: Context) -> None:
    m = ctx.measurements
    valid = (m.tracking_valid == 1) & np.isin(m.outcome, ("applied", "ignored_manual", "controller_fault"))
    n = int(np.count_nonzero(valid))
    if n == 0:
        ctx.skip("tracker timing honesty", "no valid tracker measurements")
        return
    unknown = valid & ~m.frame_known
    mismatch = valid & m.frame_known & (m.claimed_capture_ns != m.frame_capture_ns)
    bad = int(np.count_nonzero(unknown | mismatch))
    examples = [{"frame_seq": int(m.frame_seq[i]), "camera_id": int(m.camera_id[i]),
                 "claimed_ns": int(m.claimed_capture_ns[i]),
                 "frame_ns": None if not m.frame_known[i] else int(m.frame_capture_ns[i])}
                for i in np.flatnonzero(unknown | mismatch)[:5]]
    difference = (m.claimed_capture_ns - m.frame_capture_ns)[mismatch] / 1e6
    ctx.metrics["timing_honesty"] = {"valid": n, "capture_mismatch": int(np.count_nonzero(mismatch)),
                                     "unknown_frame": int(np.count_nonzero(unknown))}
    if bad:
        ctx.add("tracker.capture_time_mismatch", ("problem", "high"),
                f"{bad} of {n} measurements claim a capture time that is not their frame's "
                + (f"(median {np.median(difference):+.1f} ms off)." if difference.size else "(frame unknown)."),
                {"mismatched": int(np.count_nonzero(mismatch)), "unknown_frame": int(np.count_nonzero(unknown)),
                 "valid": n, "median_difference_ms": r(np.median(difference)) if difference.size else None,
                 "examples": examples, "time_window_s": time_window(m.received_s[unknown | mismatch])},
                ["capture_time_errors"])
    known = valid & m.frame_known
    off_actual = known & (np.abs(m.claimed_fov_rad - m.actual_fov_rad) > FOV_TOLERANCE_RAD)
    as_sent = off_actual & np.isfinite(m.metadata_fov_rad) & \
        (np.abs(m.claimed_fov_rad - m.metadata_fov_rad) <= FOV_TOLERANCE_RAD)
    tracker_fault = off_actual & ~as_sent
    dropped = tracker_fault & ~np.isfinite(m.metadata_fov_rad)
    ctx.metrics["fov_honesty"] = {"known": int(np.count_nonzero(known)),
                                  "claim_differs_from_actual": int(np.count_nonzero(off_actual)),
                                  "claim_equals_stale_metadata": int(np.count_nonzero(as_sent)),
                                  "tracker_mismatch": int(np.count_nonzero(tracker_fault))}
    if np.any(as_sent):
        k = int(np.count_nonzero(as_sent))
        ctx.add("simulator.metadata_fov_stale", ("warning", "high"),
                f"For {k} frames the metadata the simulator sent gave a FOV newer than the one the frame "
                "was rendered with (during a zoom); the tracker used what it was sent.",
                {"frames": k, "max_difference_deg": r(math.degrees(float(np.max(np.abs(
                    m.claimed_fov_rad[as_sent] - m.actual_fov_rad[as_sent]))))),
                 "time_window_s": time_window(m.received_s[as_sent], pad_s=0.5)}, ["fov_timeline"])
    if np.any(tracker_fault):
        k = int(np.count_nonzero(tracker_fault))
        worst = float(np.max(np.abs(m.claimed_fov_rad[tracker_fault] - m.actual_fov_rad[tracker_fault])))
        ctx.add("tracker.fov_claim_mismatch", ("problem", "high"),
                f"{k} of {int(np.count_nonzero(known))} measurements claim a FOV that is neither the frame's "
                f"FOV nor the one its metadata gave (up to {math.degrees(worst):.2f} deg off).",
                {"mismatched": k, "metadata_dropped_for": int(np.count_nonzero(dropped)),
                 "max_difference_deg": r(math.degrees(worst)),
                 "time_window_s": time_window(m.received_s[tracker_fault], pad_s=0.5)}, ["fov_timeline"])


def latency(ctx: Context) -> None:
    m = ctx.measurements
    use = m.usable
    if np.count_nonzero(use) < 3:
        ctx.skip("tracker latency", "fewer than 3 usable measurements")
        return
    values = m.received_s[use] - m.frame_capture_ns[use]/1e9
    order = np.argsort(m.received_s[use])
    values = values[order]
    p50, p95 = float(np.percentile(values, 50)), float(np.percentile(values, 95))
    try:
        ci = block_bootstrap(lambda v: float(np.percentile(v, 95)), [values],
                             block=max(5, values.size // 40),
                             resamples=ctx.config["statistics"]["bootstrap_resamples"])
    except ValueError:
        ci = None
    ctx.metrics["latency_s"] = {"p50": r(p50), "p95": r(p95), "max": r(float(values.max())),
                                "min": r(float(values.min())), "samples": int(values.size)}
    ctx.add("tracker.latency_high",
            ctx.grade(p95, ci, ctx.config["tracker"]["latency_p95_s"], int(values.size)),
            f"Tracker measurements reach the tower {p95*1e3:.0f} ms after capture (95th percentile; "
            f"median {p50*1e3:.0f} ms).",
            {"p50_s": r(p50), "p95_s": r(p95), "p95_ci_s": r(ci) if ci else None, "max_s": r(float(values.max()))},
            ["latency_histogram"])


def lag(ctx: Context, geom: dict[str, Any]) -> None:
    """Reporting lag from the geometry fit's bearing-rate coefficient (L = -b / k)."""
    lags = {a: v for a, v in ctx.shared.get("geometry_lags", {}).items() if v is not None and math.isfinite(v[1])}
    frame_steps = _frame_interval_steps(ctx, geom["camera"])
    if not lags or frame_steps is None:
        ctx.skip("tracker.lag", "the true bearing never changed fast enough to measure a lag")
        return
    axis = min(lags, key=lambda a: lags[a][1])
    estimate, se = lags[axis]
    dt = frame_steps*ctx.run.step_s
    frames = estimate/dt
    ci = ((estimate - ctx.z*se)/dt, (estimate + ctx.z*se)/dt)
    n = int(ctx.metrics.get("tracker_geometry", {}).get("samples", 0))
    ctx.metrics["tracker_lag"] = {"lag_s": r(estimate), "lag_se_s": r(se), "axis": axis,
                                  "by_axis_s": {a: r(list(v)) for a, v in lags.items()}, "frame_interval_s": r(dt)}
    ctx.add("tracker.lag", ctx.grade(frames, ci, ctx.config["tracker"]["lag_frames"], n, two_sided=True),
            f"The tracker's reported bearing trails the true bearing at its frame's capture time by "
            f"{estimate*1e3:.0f} ms ({frames:.1f} frames).",
            {"axis": axis, "lag_s": r(estimate), "lag_ci_s": r([estimate - ctx.z*se, estimate + ctx.z*se]),
             "lag_frames": r(frames), "samples": n}, ["bearing_timeseries"])


def _frame_interval_steps(ctx: Context, camera: int) -> int | None:
    frames = ctx.run.frames
    sel = frames["camera_id"] == camera
    if np.count_nonzero(sel) < 2:
        return None
    diffs = np.diff(np.sort(frames["capture_ns"][sel]))
    return int(round(float(np.median(diffs)) / (ctx.run.step_s*1e9)))


# ------------------------------------------------------------------ feedforward
def feedforward(ctx: Context) -> None:
    m, assoc, run = ctx.measurements, ctx.association, ctx.run
    target = run.truth.targets[assoc.tracked]
    mask = tracked_samples(ctx) & (m.feedforward_valid == 1) & np.isfinite(m.ffx_deg_s)
    capture = {(int(c), int(s)): int(round(n/(run.step_s*1e9))) for c, s, n in zip(
        run.frames["camera_id"], run.frames["frame_seq"], run.frames["capture_ns"])}
    previous = np.array([capture.get((int(c), int(s) - 1), -1) if mask[i] else -1
                         for i, (c, s) in enumerate(zip(m.camera_id, m.frame_seq))])
    mask &= previous >= 0
    if np.count_nonzero(mask) < ctx.min_samples:
        ctx.skip("tracker feedforward", f"fewer than {ctx.min_samples} valid feedforward samples")
        return
    true_x = np.full(len(m), np.nan); true_y = true_x.copy(); rot_x = true_x.copy(); rot_y = true_x.copy()
    accel_x = true_x.copy(); accel_y = true_x.copy()
    for camera in np.unique(m.camera_id[mask]).astype(int):
        sel = mask & (m.camera_id == camera)
        now, prev = m.capture_step[sel], previous[sel]
        rates = los_rates(run.truth, ctx.mounts[camera], target, now, prev)
        earlier = los_rates(run.truth, ctx.mounts[camera], target, prev, 2*prev - now)
        omega, ok = camera_angular_rate(run.truth, ctx.mounts[camera], now, prev)
        rays = rays_from_angles(np.radians(m.ax_deg[sel]), np.radians(m.ay_deg[sel]))
        ax, ay = apparent_rate(rays, omega)
        good = rates["valid"] & ok
        true_x[sel] = np.where(good, rates["x_deg_s"], np.nan)
        true_y[sel] = np.where(good, rates["y_deg_s"], np.nan)
        span = (now - prev)*run.step_s
        accel_x[sel] = np.where(good & earlier["valid"], (rates["x_deg_s"] - earlier["x_deg_s"])/span, np.nan)
        accel_y[sel] = np.where(good & earlier["valid"], (rates["y_deg_s"] - earlier["y_deg_s"])/span, np.nan)
        rot_x[sel], rot_y[sel] = np.degrees(ax), np.degrees(ay)
    mask &= np.isfinite(true_x) & np.isfinite(true_y)
    n = int(np.count_nonzero(mask))
    if n < ctx.min_samples:
        ctx.skip("tracker feedforward", "too few feedforward samples with truth on both frames")
        return
    camera = int(np.bincount(m.camera_id[mask].astype(int)).argmax())
    focal = run.camera_size(camera)[0] / (2*math.tan(float(np.median(m.actual_fov_rad[mask]))/2))
    z = ctx.z
    results = {}
    for axis, rep, true, rot, accel in (("x", m.ffx_deg_s, true_x, rot_x, accel_x),
                                        ("y", m.ffy_deg_s, true_y, rot_y, accel_y)):
        y, t, a, d = rep[mask], true[mask], rot[mask], accel[mask]
        # While the camera follows the target its own rotation is nearly collinear
        # with the line-of-sight rate (a = -t), and rotation left in would look like
        # a scale error. Only the part of the rotation independent of the target's
        # motion (operator slews, acquisition, vehicle motion) separates the two.
        tc, ac = t - t.mean(), a - a.mean()
        independent = ac - (ac @ tc)/(tc @ tc)*tc if tc @ tc > 0 else ac
        excited = np.std(independent) > max(0.2, 0.2*np.std(t))
        # ff(t) = k rate(t - L) ~ k rate - k L d/dt rate: the rate's derivative as a
        # regressor measures the feedforward's lag without biasing k.
        finite_d = np.isfinite(d)
        with_lag = np.count_nonzero(finite_d) >= ctx.min_samples and np.std(d[finite_d]) > 0
        columns = [t] + ([np.where(finite_d, d, np.nan)] if with_lag else []) + ([a] if excited else []) \
            + [np.ones(n)]
        fit = robust_least_squares(columns, y)
        c, se = fit.coefficients, fit.se
        index = 1
        lag = None
        if with_lag:
            lag = (float(-c[1]/c[0]), float(se[1]/abs(c[0]))) if c[0] != 0 else None
            index = 2
        results[axis] = {"k": c[0], "k_se": se[0], "rotation": c[index] if excited else None,
                         "rotation_se": se[index] if excited else None, "sigma": fit.scale,
                         "lag_s": lag[0] if lag else None, "lag_se_s": lag[1] if lag else None,
                         "span": float(np.percentile(t, 95) - np.percentile(t, 5)), "n": fit.n}
    ctx.shared["ff_truth"] = {"mask": mask, "true_x": true_x, "true_y": true_y,
                              "k": (results["x"]["k"], results["y"]["k"])}
    ctx.metrics["feedforward"] = {axis: {k: r(v) for k, v in res.items()} for axis, res in results.items()}
    ctx.metrics["feedforward"]["samples"] = n
    charts = ["feedforward_vs_true"]
    axis = max(results, key=lambda a: results[a]["span"])
    res = results[axis]
    k, k_se = res["k"], res["k_se"]
    if res["span"] < 2.0:
        ctx.skip("tracker feedforward scale", f"true line-of-sight rate spans only {res['span']:.2f} deg/s")
    else:
        units = {"rad/s sent as deg/s": 1/57.29577951308232,
                 "px/s sent as deg/s": focal*math.pi/180}
        matched = next((label for label, value in units.items() if abs(k/value - 1) < 0.15), None)
        evidence = {"axis": axis, "k": r(k, 5), "k_ci": r([k - z*k_se, k + z*k_se], 5), "samples": res["n"]}
        if matched:
            ctx.add("tracker.ff_units", ("problem", "high" if res["n"] >= ctx.min_samples else "medium"),
                    f"The tracker's feedforward is {k:.4g}x the true line-of-sight rate: {matched}.",
                    {**evidence, "expected_ratio": r(units[matched], 5)}, charts)
        elif k < 0:
            ctx.add("tracker.ff_sign", ("problem", "high" if k + z*k_se < 0 else "medium"),
                    f"The tracker's feedforward has the wrong sign ({k:.3f}x the true rate).", evidence, charts)
        else:
            ctx.add("tracker.ff_scale",
                    ctx.grade(k - 1, (k - 1 - z*k_se, k - 1 + z*k_se), ctx.config["tracker"]["ff_scale_error"],
                              res["n"], two_sided=True),
                    f"The tracker's feedforward is {k:.2f}x the true line-of-sight rate.", evidence, charts)
    if res["rotation"] is not None:
        beta, beta_se = res["rotation"], res["rotation_se"]
        ctx.add("tracker.ff_camera_rotation",
                ctx.grade(beta, (beta - z*beta_se, beta + z*beta_se), ctx.config["tracker"]["ff_camera_rotation"],
                          res["n"], two_sided=True),
                f"The tracker's feedforward contains {beta:+.2f}x the camera's own rotation "
                "(the gyro rotation was not removed)." if beta > 0 else
                f"The tracker's feedforward contains {beta:+.2f}x the camera's own rotation "
                "(removed with the wrong sign or twice).",
                {"axis": axis, "coefficient": r(beta), "coefficient_ci": r([beta - z*beta_se, beta + z*beta_se])},
                charts)
    else:
        ctx.skip("tracker.ff_camera_rotation", "the camera never rotated independently of the target while "
                 "feedforward was valid (rotation left in cannot be told from a scale error)")
    ff_lag(ctx, results)


def ff_lag(ctx: Context, results: dict[str, Any]) -> None:
    """Feedforward lag from the rate-derivative coefficient of the feedforward fit."""
    lags = {a: (res["lag_s"], res["lag_se_s"]) for a, res in results.items()
            if res["lag_s"] is not None and math.isfinite(res["lag_se_s"])}
    if not lags:
        ctx.skip("tracker.ff_lag", "the true line-of-sight rate never changed enough to measure a lag")
        return
    axis = min(lags, key=lambda a: lags[a][1])
    estimate, se = lags[axis]
    ci = (estimate - ctx.z*se, estimate + ctx.z*se)
    ctx.metrics.setdefault("feedforward", {})["lag_s"] = r(estimate)
    ctx.add("tracker.ff_lag",
            ctx.grade(estimate, ci, ctx.config["tracker"]["ff_lag_s"], results[axis]["n"], two_sided=True),
            f"The tracker's feedforward trails the true line-of-sight rate by {estimate*1e3:.0f} ms.",
            {"axis": axis, "lag_s": r(estimate), "lag_ci_s": r(list(ci)), "samples": results[axis]["n"]},
            ["feedforward_vs_true"])


# ------------------------------------------------------------------ input health
def refusals(ctx: Context) -> None:
    run = ctx.run
    p = run.packets
    kind = p["kind"]
    tracker_packets = np.isin(kind, ("measurement", "fov"))
    n = int(np.count_nonzero(tracker_packets))
    refused = tracker_packets & (p["outcome"] == "refused")
    k = int(np.count_nonzero(refused))
    reasons = Counter(str(x) for x in p["reason"][refused])
    rejected = dict(run.rejected_datagrams)
    total_rejected = sum(rejected.values())
    ctx.metrics["refusals"] = {"tracker_packets": n, "refused": k, "reasons": dict(reasons.most_common(10)),
                               "undecodable_datagrams": rejected}
    total = n + total_rejected
    bad = k + total_rejected
    if total == 0:
        ctx.skip("tracker.refusals", "the tower handled no tracker packets")
        return
    fraction = bad / total
    times = p["received_s"][refused]
    ctx.add("tracker.refusals", ctx.grade(fraction, wilson(bad, total, ctx.z),
                                          ctx.config["tracker"]["refused_fraction"], total),
            f"The tower refused {bad} of {total} tracker datagrams ({fraction:.1%}); most often: "
            f"{(reasons.most_common(1)[0][0] if reasons else next(iter(rejected), 'undecodable'))}.",
            {"refused_packets": k, "undecodable_datagrams": total_rejected, "total": total,
             "reasons": dict(reasons.most_common(10)), "undecodable_reasons": rejected,
             "first_refusal_s": r(float(times.min())) if times.size else None,
             "last_refusal_s": r(float(times.max())) if times.size else None,
             "time_window_s": time_window(times)}, ["refusals_timeline"])
