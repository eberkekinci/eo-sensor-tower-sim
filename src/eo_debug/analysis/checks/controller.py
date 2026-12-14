"""Controller link: any track controller's direction, health and cost, plus the
default PID's internals when its diagnostics are recorded.

Works for every controller from steps.csv alone:
- direction: the controller's output, as the bearing rate it demands (output
  joint rates through the joint Jacobian at the held measurement's ray), against
  the error it was given (the held measurement's bearing minus the aim offset).
  A controller must push against its error: a significantly positive slope is a
  sign error in the controller, independent of any tracker fault. Inside the
  controller's deadband (diagnostic or loop model) the error it acts on is zero;
- errors: operator_summary.json controller_errors and controller_output_refused;
- call time: 99th percentile of controller_call_ns against the step;
- resets per minute of steady tracking (authority changes and acquisitions not counted).

Optional, by diagnostic name (the default PID provides them):
- `error_pan`, `error_tilt` (rad): the compensated error the controller used,
  against the true error at the step mapped through the tracker's fitted
  geometry, so tracker scale and bias are not blamed on the compensation;
- `saturated` (0/1): share of controller calls with a downstream limit acting;
- loop_model `deadband_px` with an outcome oscillation whose amplitude is close
  to the deadband angle: a deadband limit cycle.
"""
from __future__ import annotations

import math
from collections import Counter
from types import SimpleNamespace

import numpy as np

from ..estimators import block_bootstrap, robust_least_squares, robust_line
from ..truth import apparent_rate, rays_from_angles
from . import Context, held_measurements, r, step_rows, step_truth, time_window, wilson


def check(ctx: Context) -> None:
    steps = ctx.run.steps
    called = np.isfinite(steps["controller_pan_rate_rad_s"]) & np.isfinite(steps["controller_tilt_rate_rad_s"])
    ctx.metrics["controller"] = {"class": ctx.run.controller, "calls": int(np.count_nonzero(called)),
                                 "diagnostic_fields": list(ctx.run.diagnostic_fields),
                                 "loop_model": ctx.run.loop_model.source}
    errors(ctx)
    if not called.any():
        ctx.skip("controller direction, call time, compensation and saturation",
                 "the controller was never called")
        return
    direction(ctx, called)
    call_time(ctx, called)
    resets(ctx)
    compensation(ctx, called)
    saturation(ctx, called)
    deadband(ctx)


def demanded_bearing_rates(ctx: Context, called: np.ndarray, ray_ax: np.ndarray,
                           ray_ay: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Bearing rates (rad/s) the controller's joint-rate output produces at a ray."""
    steps = ctx.run.steps
    pan, tilt = steps["controller_pan_rate_rad_s"], steps["controller_tilt_rate_rad_s"]
    angle = steps["tilt_rad"]
    omega = np.stack([-np.sin(angle)*pan, tilt, np.cos(angle)*pan], axis=1)
    rays = rays_from_angles(np.nan_to_num(ray_ax), np.nan_to_num(ray_ay))
    ux, uy = apparent_rate(rays, np.nan_to_num(omega))
    return np.where(called, ux, np.nan), np.where(called, uy, np.nan)


def _rotation_since_capture(ctx: Context, held, use) -> tuple[np.ndarray, np.ndarray]:
    """Bearing change (rad) of the held ray from the camera's rotation between the
    measurement's capture and the step (truth sensor-head rows, camera mount)."""
    from ..truth import bearing_angles
    run, steps = ctx.run, ctx.run.steps
    truth = run.truth
    sx, sy = np.full(steps.rows, np.nan), np.full(steps.rows, np.nan)
    if truth.head_rotation is None:
        return sx, sy
    now = step_rows(run)
    capture = np.where(np.isfinite(steps["measurement_capture_ns"]),
                       np.rint(steps["measurement_capture_ns"]/(run.step_s*1e9)), -1).astype(int)
    camera = steps["measurement_camera_id"]
    for camera_id in np.unique(camera[use & np.isfinite(camera)]).astype(int):
        if camera_id not in ctx.mounts:
            continue
        sel = use & (camera == camera_id) & (capture >= 0) & (capture < truth.count) & (now < truth.count)
        if not sel.any():
            continue
        mount = ctx.mounts[camera_id].rotation
        r_cap = truth.head_rotation[capture[sel]] @ mount
        r_now = truth.head_rotation[now[sel]] @ mount
        d_cap = rays_from_angles(held["ax"][sel], held["ay"][sel])
        world = np.einsum("nij,nj->ni", r_cap, d_cap)
        d_now = np.einsum("nji,nj->ni", r_now, world)
        ax, ay, _ = bearing_angles(d_now)
        sx[sel], sy[sel] = ax - held["ax"][sel], ay - held["ay"][sel]
    return sx, sy


def _inside_deadband(ctx: Context, axis: str, error: np.ndarray, focal: np.ndarray) -> np.ndarray:
    """Steps on which the controller was inside its deadband on `axis`: the
    `deadband_<pan|tilt>` diagnostic when recorded, else the loop model's
    `deadband_px` against the error (rad, compensated as the PID does); none if
    the controller reports no deadband."""
    flag = _diagnostic(ctx, f"deadband_{'pan' if axis == 'x' else 'tilt'}")
    if flag is not None:
        return np.nan_to_num(flag) > 0.5
    band_px = (ctx.run.loop_model.model or {}).get("deadband_px")
    if not band_px:
        return np.zeros(ctx.run.steps.rows, bool)
    with np.errstate(invalid="ignore"):
        return np.abs(error) < np.arctan(band_px/focal)


def direction(ctx: Context, called: np.ndarray) -> None:
    held = held_measurements(ctx)
    truth = step_truth(ctx)
    steps = ctx.run.steps
    widths = np.array([ctx.run.camera_size(int(c))[0] if np.isfinite(c) else np.nan
                       for c in steps["measurement_camera_id"]])
    focal = widths / (2*np.tan(steps["measurement_fov_rad"]/2))
    desired = (np.arctan(np.nan_to_num(steps["offset_x_px"])/focal),
               np.arctan(np.nan_to_num(steps["offset_y_px"])/focal))
    use = called & held["known"]
    if np.count_nonzero(use) < ctx.min_samples:
        ctx.skip("controller.wrong_direction", "too few controller calls with a known held measurement")
        return
    ux, uy = demanded_bearing_rates(ctx, called, held["ax"], held["ay"])
    # A controller also cancels the target's motion (the feedforward it was given)
    # and the vehicle's rotation; both correlate with the lagging error, so they
    # are regressors too and only the error's own coefficient is the direction.
    angle = steps["tilt_rad"]
    joint = np.stack([-np.sin(angle)*steps["joint_pan_rate_rad_s"], steps["joint_tilt_rate_rad_s"],
                      np.cos(angle)*steps["joint_pan_rate_rad_s"]], axis=1)
    gyro = np.stack([steps[f"gyro_{a}_rad_s"] for a in "xyz"], axis=1)
    rays = rays_from_angles(np.nan_to_num(held["ax"]), np.nan_to_num(held["ay"]))
    vx, vy = apparent_rate(rays, np.nan_to_num(gyro - joint))
    # The camera's own rotation since capture moved the target in the image too
    # (a controller may compensate it, as the PID does with the gyro): the held
    # ray rotated from the capture row to the step row, from the sensor-head truth.
    sx, sy = _rotation_since_capture(ctx, held, use)
    # The controller's response to each new measurement: where the held
    # measurement changes, the output's change against the input's change. Slow
    # internal states (an integrator, filtered feedforward) and the target's
    # motion barely move in one step, so the proportional response dominates and
    # differencing removes their correlation with the lagging error.
    seq = steps["measurement_seq"]
    resets = np.array([bool(text) for text in steps["reset_events"]])
    arrival = np.zeros(steps.rows, bool)
    arrival[1:] = (use[1:] & use[:-1] & (seq[1:] != seq[:-1]) & ~resets[1:])
    age = steps["measurement_age_s"]
    z = ctx.z
    results = {}
    for axis, u, e, ff, v, since in (("x", ux, held["ax"] - desired[0], held["ffx"], vx, sx),
                                     ("y", uy, held["ay"] - desired[1], held["ffy"], vy, sy)):
        p = e + since                         # the error now, but for the target's motion
        # Inside a deadband the controller ignores the error by design: the error
        # it acts on is zero there, so the fit uses that (mixed in unchanged, the
        # ignored errors can tip the robust fit either way).
        outside = ~_inside_deadband(ctx, axis, p + ff*age, focal)
        diff = lambda x: np.concatenate([[np.nan], np.diff(x)])
        du, dp, dff, dffage, dv = diff(u), diff(p*outside), diff(ff), diff(ff*age*outside), diff(v)
        # Only arrivals that changed the error it acts on say anything about the
        # sign; inside the deadband on both steps they would only outvote those.
        keep = arrival & np.isfinite(du) & np.isfinite(dp) & (dp != 0)
        n = int(np.count_nonzero(keep))
        if n < ctx.min_samples or np.std(dp[keep]) == 0:
            continue
        columns = [dp[keep]] + [c[keep] for c in (dff, dffage, dv) if np.std(c[keep]) > 0] + [np.ones(n)]
        robust = robust_least_squares(columns, du[keep])
        fit = SimpleNamespace(slope=float(robust.coefficients[0]), n=robust.n,
                              slope_ci=lambda z, c=robust: (float(c.coefficients[0] - z*c.se[0]),
                                                            float(c.coefficients[0] + z*c.se[0])))
        against_truth = None
        if truth is not None:
            t = (truth["ex"] if axis == "x" else truth["ey"])
            k2 = use & np.isfinite(t) & np.isfinite(u)
            if np.count_nonzero(k2) >= ctx.min_samples and np.std(t[k2]) > 0:
                against_truth = robust_line(t[k2], u[k2]).slope
        results[axis] = (fit, against_truth)
        ctx.chart("controller_direction", **{f"{axis}_error_change": dp[keep], f"{axis}_rate_change": du[keep],
                                             f"{axis}_slope": fit.slope})
    if not results:
        ctx.skip("controller.wrong_direction", f"fewer than {ctx.min_samples} new measurements arrived "
                 "while the controller ran")
        return
    ctx.metrics["controller"]["direction_slope_per_s"] = {
        a: {"response_to_new_measurement": r(f.slope), "ci": r(list(f.slope_ci(z))),
            "levels_vs_true_error": r(t), "arrivals": f.n}
        for a, (f, t) in results.items()}
    axis = max(results, key=lambda a: results[a][0].slope)
    fit, against_truth = results[axis]
    lo, hi = fit.slope_ci(z)
    if lo <= 0:      # not significantly pushing the wrong way
        return
    ctx.add("controller.wrong_direction",
            ctx.grade(fit.slope, (lo, hi), ctx.config["controller"]["wrong_direction_slope_per_s"], fit.n),
            f"The controller pushes the {axis} bearing the wrong way: when a new measurement shows a larger "
            f"error its demanded bearing rate grows with it ({fit.slope:+.2f}/s; a stabilising controller "
            "is negative).",
            {"axis": axis, "slope_per_s": r(fit.slope), "slope_ci_per_s": r([lo, hi]),
             "slope_vs_true_error_per_s": r(against_truth), "samples": fit.n}, ["controller_direction"])


def errors(ctx: Context) -> None:
    summary = ctx.run.operator_summary
    if summary is None:
        ctx.skip("controller.errors", "operator_summary.json is missing")
        return
    operator = summary.get("operator", {})
    counts = {name: int(operator.get(name, 0) or 0)
              for name in ("controller_errors", "controller_output_refused")}
    ctx.metrics["controller"]["errors"] = counts
    total = sum(counts.values())
    if total:
        minutes = float(ctx.run.steps["sim_time_s"][-1])/60 if ctx.run.steps.rows else 0
        ctx.add("controller.errors", ("problem", "high"),
                f"The controller failed {total} time(s): {counts['controller_errors']} exception(s) and "
                f"{counts['controller_output_refused']} refused output(s); each stopped the tower.",
                {**counts, "per_minute": r(total/minutes) if minutes else None}, ["controller_events"])


def call_time(ctx: Context, called: np.ndarray) -> None:
    calls = ctx.run.steps["controller_call_ns"][called]
    calls = calls[np.isfinite(calls)]
    if calls.size < ctx.min_samples:
        ctx.skip("controller.slow_call", "too few timed controller calls")
        return
    step_ns = ctx.run.step_s*1e9
    fraction = calls/step_ns
    p99 = float(np.percentile(fraction, 99))
    try:
        ci = block_bootstrap(lambda v: float(np.percentile(v, 99)), [fraction], block=max(10, fraction.size//40),
                             resamples=ctx.config["statistics"]["bootstrap_resamples"])
    except ValueError:
        ci = None
    ctx.metrics["controller"]["call_us"] = {"p50": r(float(np.percentile(calls, 50))/1e3),
                                            "p99": r(float(np.percentile(calls, 99))/1e3),
                                            "max": r(float(calls.max())/1e3)}
    ctx.add("controller.slow_call",
            ctx.grade(p99, ci, ctx.config["controller"]["call_p99_step_fraction"], int(calls.size)),
            f"The controller's update takes {p99:.0%} of the {ctx.run.step_s*1e3:g} ms step at the 99th "
            "percentile (wall time on the simulation thread).",
            {"p99_step_fraction": r(p99), "p99_ci": r(ci) if ci else None,
             "p99_us": r(float(np.percentile(calls, 99))/1e3)}, ["controller_call_time"])


def resets(ctx: Context) -> None:
    """Resets per minute of steady tracking.

    Resets the operator or an authority change causes are not counted: a reset on a step
    where the tower was not in TRACKER on that step and the one before (MODE, CENTER,
    STOP, a tracker clear), and each tracking segment's first new-source reset (the
    acquisition's first measurement). They are reported separately.
    """
    steps = ctx.run.steps
    tracker = steps["mode"] == "TRACKER"
    tracking_min = float(np.count_nonzero(tracker))*ctx.run.step_s/60
    events, authority, acquisitions = Counter(), Counter(), 0
    counted_steps = []
    acquired = False
    for i, text in enumerate(steps["reset_events"]):
        steady = bool(tracker[i]) and i > 0 and bool(tracker[i - 1])
        if not steady:
            acquired = False
        if not text:
            continue
        names = str(text).split("|")
        if not steady:
            authority.update(names)
            continue
        first = next((n for n in names if n.lower() == "new_source"), None)
        if not acquired and first is not None:
            names.remove(first)
            acquisitions += 1
        acquired = True
        if names:
            events.update(names)
            counted_steps.append(i)
    count = sum(events.values())
    ctx.metrics["controller"]["resets"] = dict(events)
    ctx.metrics["controller"]["resets_not_counted"] = {"authority_changes": dict(authority),
                                                       "acquisitions": acquisitions}
    if tracking_min < 10/60:
        ctx.skip("controller.reset_storm", "less than 10 s of tracking")
        return
    rate = count/tracking_min
    reset_times = steps["sim_time_s"][np.array(counted_steps, int)]
    half = ctx.z*math.sqrt(max(count, 1))/tracking_min
    ctx.add("controller.reset_storm",
            ctx.grade(rate, (rate - half, rate + half), ctx.config["controller"]["resets_per_minute"], count),
            f"The tower reset the controller {rate:.0f} times per minute of steady tracking "
            f"({', '.join(f'{k} {v}' for k, v in events.most_common())}).",
            {"resets": dict(events), "per_minute": r(rate), "tracking_minutes": r(tracking_min),
             "not_counted": {"authority_changes": dict(authority), "acquisitions": acquisitions},
             **({"time_window_s": time_window(reset_times)} if reset_times.size else {})},
            ["controller_events"])


def _diagnostic(ctx: Context, name: str) -> np.ndarray | None:
    column = f"ctl_{name}"
    return ctx.run.steps[column] if name in ctx.run.diagnostic_fields and column in ctx.run.steps else None


def compensation(ctx: Context, called: np.ndarray) -> None:
    pan, tilt = _diagnostic(ctx, "error_pan"), _diagnostic(ctx, "error_tilt")
    truth = step_truth(ctx)
    if pan is None or tilt is None:
        ctx.skip("controller.compensation_error", "the controller records no error_pan/error_tilt diagnostics")
        return
    if truth is None:
        ctx.skip("controller.compensation_error", "no tracked target")
        return
    assoc = ctx.association
    corr = assoc.correction
    camera = truth["camera"]
    held = held_measurements(ctx)
    index = held["index"]
    # Only steps holding a measurement of the tracked target (another target's
    # measurement is the tracker's identity fault, not compensation).
    tracked = assoc.candidates.index(assoc.tracked)
    of_target = held["known"] & (assoc.assigned[np.where(held["known"], index, 0)] == tracked)
    use = called & truth["valid"] & np.isfinite(pan) & np.isfinite(tilt) & of_target
    # The tracker's own feedforward error moves the propagated error by
    # (given - true rate) x age; remove it, so a feedforward fault stays the tracker's.
    ff_truth = ctx.shared.get("ff_truth")
    age = ctx.run.steps["measurement_age_s"]
    if ff_truth is not None:
        safe = np.where(held["known"], index, 0)
        known_rate = held["known"] & ff_truth["mask"][safe]
        use &= known_rate
        ff_error_x = held["ffx"] - ff_truth["k"][0]*np.radians(ff_truth["true_x"][safe])
        ff_error_y = held["ffy"] - ff_truth["k"][1]*np.radians(ff_truth["true_y"][safe])
    else:
        ff_error_x = ff_error_y = np.zeros(use.size)
    # Without gyro compensation (the measurement's flag) the camera's rotation since
    # capture cannot be propagated; the ideal is then the error without it.
    since_x, since_y = _rotation_since_capture(ctx, held, use)
    use &= np.isfinite(since_x) & np.isfinite(since_y)
    off = ~held["gyro"]
    since_x, since_y = np.where(off, since_x, 0.0), np.where(off, since_y, 0.0)
    residual, rows = [], []
    for camera_id in np.unique(camera[use]).astype(int):
        sel = use & (camera == camera_id)
        kx, ky = corr.k.get(camera_id, (1.0, 1.0))
        cx, cy = corr.c.get(camera_id, (0.0, 0.0))
        # What a perfect propagation of this tracker's measurement would give now.
        px = np.arctan(kx*np.tan(truth["ax"][sel]) + cx) - truth["desired_x"][sel]
        py = np.arctan(ky*np.tan(truth["ay"][sel]) + cy) - truth["desired_y"][sel]
        f = truth["focal"][sel]
        dx = pan[sel] - (px - since_x[sel]) - ff_error_x[sel]*age[sel]
        dy = tilt[sel] - (py - since_y[sel]) - ff_error_y[sel]*age[sel]
        residual.append(np.stack([dx*f, dy*f], axis=1))
        rows.append(np.flatnonzero(sel))
    if not residual or sum(len(x) for x in residual) < ctx.min_samples:
        ctx.skip("controller.compensation_error", "too few controller calls with truth")
        return
    values = np.concatenate(residual)
    order = np.argsort(np.concatenate(rows), kind="stable")
    ctx.chart("compensation_error", step=np.concatenate(rows)[order], error_px=values[order])
    noise = ctx.association.correction.sigma_px
    noise_px = float(np.median(list(noise.values()))) if noise else 0.0

    def statistic(x, y):
        return math.sqrt(max(0.0, float(np.mean(x*x + y*y)) - 2*noise_px**2))

    estimate = statistic(values[:, 0], values[:, 1])
    try:
        ci = block_bootstrap(statistic, [values[:, 0], values[:, 1]], block=max(25, len(values)//40),
                             resamples=ctx.config["statistics"]["bootstrap_resamples"])
    except ValueError:
        ci = None
    mean = values.mean(axis=0)
    ctx.metrics["controller"]["compensation_error_px"] = {"rms_beyond_tracker_noise": r(estimate),
                                                          "mean": r(list(mean)), "tracker_noise_px": r(noise_px)}
    ctx.add("controller.compensation_error",
            ctx.grade(estimate, ci, ctx.config["controller"]["compensation_error_px"], len(values)),
            f"The controller's age-compensated error differs from the true error now by {estimate:.1f} px "
            "RMS beyond the tracker's own noise (latency compensation or its gyro/feedforward input).",
            {"rms_px": r(estimate), "rms_ci_px": r(ci) if ci else None, "mean_px": r(list(mean)),
             "tracker_noise_px": r(noise_px), "samples": len(values)}, ["compensation_error"])


def saturation(ctx: Context, called: np.ndarray) -> None:
    flag = _diagnostic(ctx, "saturated")
    if flag is None:
        ctx.skip("controller.saturation", "the controller records no saturated diagnostic")
        return
    use = called & np.isfinite(flag)
    n = int(np.count_nonzero(use))
    if n < ctx.min_samples:
        ctx.skip("controller.saturation", "too few controller calls")
        return
    k = int(np.count_nonzero(flag[use] > 0.5))
    fraction = k/n
    saturated_times = ctx.run.steps["sim_time_s"][use & (flag > 0.5)]
    ctx.metrics["controller"]["saturated_fraction"] = r(fraction)
    ctx.add("controller.saturation",
            ctx.grade(fraction, wilson(k, n, ctx.z), ctx.config["controller"]["saturation_fraction"], n),
            f"A downstream limit (rate, acceleration or joint-limit shaping) changed the controller's "
            f"demand on {fraction:.0%} of its calls.",
            {"fraction": r(fraction), "saturated_calls": k, "calls": n,
             "time_window_s": time_window(saturated_times)}, ["controller_terms"])


def deadband(ctx: Context) -> None:
    """The deadband limiting precision: inside it the controller does not correct
    (the PID zeroes the error and freezes its integrator), so the true error
    wanders or hunts across it. Per axis over the settled tracking: the error's
    excursion ((p95 - p5)/2, px) at least the oscillation warning level, between
    `deadband_cycle_ratio_range` times the deadband, with the controller inside
    its deadband on most calls (the `deadband_<axis>` diagnostic flags)."""
    model = ctx.run.loop_model.model
    band_px = (model or {}).get("deadband_px")
    if not band_px:
        ctx.skip("controller.deadband_limit_cycle", "the controller reports no deadband")
        return
    truth = step_truth(ctx)
    settled = ctx.shared.get("settled")
    if truth is None or not settled:
        ctx.skip("controller.deadband_limit_cycle", "no settled tracking")
        return
    index = np.concatenate([np.arange(s.start, s.stop) for s in settled])
    lo, hi = ctx.config["controller"]["deadband_cycle_ratio_range"]
    levels = ctx.config["outcome"]["oscillation_amplitude_px"]
    oscillation = ctx.shared.get("oscillation")
    details, best = {}, None
    for axis, name in (("x", "pan"), ("y", "tilt")):
        e = (truth["e" + axis]*truth["focal"])[index]
        e = e[np.isfinite(e)]
        flag = _diagnostic(ctx, f"deadband_{name}")
        if e.size < ctx.min_samples or flag is None:
            continue
        share = float(np.nanmean(flag[index]))
        excursion = lambda v: float(np.percentile(v, 95) - np.percentile(v, 5))/2
        amplitude = excursion(e)
        ratio = amplitude/band_px
        details[axis] = {"excursion_px": r(amplitude), "ratio_to_deadband": r(ratio), "inside_share": r(share)}
        if not (lo <= ratio <= hi and share >= 0.5 and amplitude >= levels["warning"]):
            continue
        if best is None or amplitude > best[1]:
            try:
                ci = block_bootstrap(excursion, [e], block=max(25, e.size//40),
                                     resamples=ctx.config["statistics"]["bootstrap_resamples"])
            except ValueError:
                ci = None
            best = (axis, amplitude, ratio, share, ci, e.size)
    ctx.metrics["controller"]["deadband"] = {"deadband_px": band_px, **details}
    if best is None:
        return
    axis, amplitude, ratio, share, ci, n = best
    periodic = oscillation is not None and oscillation["axis"] == axis and not oscillation.get("forced_by_base")
    ctx.add("controller.deadband_limit_cycle", ctx.grade(amplitude, ci, levels, n),
            f"Once settled, the true {axis} error wanders +/-{amplitude:.1f} px, {ratio:.1f}x the controller's "
            f"{band_px:g} px deadband, inside which it does not correct (in the deadband on {share:.0%} of "
            "calls)" + (f"; it hunts at {oscillation['frequency_hz']:.2f} Hz." if periodic else "."),
            {"axis": axis, "deadband_px": band_px, "excursion_px": r(amplitude),
             "excursion_ci_px": r(ci) if ci else None, "ratio": r(ratio), "ratio_range": [lo, hi],
             "inside_share": r(share), "hunting_hz": r(oscillation["frequency_hz"]) if periodic else None,
             "time_window_s": time_window(ctx.run.steps["sim_time_s"][[settled[0].start, settled[-1].stop - 1]])},
            ["true_error_timeseries", "controller_terms"])
