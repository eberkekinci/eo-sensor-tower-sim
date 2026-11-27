"""Motors link: does each joint follow its commanded rate?

Per axis, the safety layer's rate setpoint (commanded) against the measured joint
rate on every step: a grid search of a pure delay d (whole steps), a first-order
time constant tau and a least-squares gain g (estimators.fit_first_order_delay).
Confidence intervals come from refitting four consecutive quarters of the run.
The setpoint reaches the motors on the next step, so a healthy plant shows
d = one step. Saturation is the share of moving steps with the setpoint at the
motor envelope (run.json motors).
"""
from __future__ import annotations

import math

import numpy as np

from ..estimators import contiguous, fit_first_order_delay
from . import Context, r, time_window, wilson

AXES = ("pan", "tilt")
MIN_EXCITATION_RAD_S = 0.005    # std of the commanded rate needed for a fit
QUARTERS = 4


def check(ctx: Context) -> None:
    fits = {}
    for axis in AXES:
        fit = _fit_axis(ctx, axis)
        if fit is not None:
            fits[axis] = fit
    ctx.shared["motor_fits"] = fits
    if fits:
        _lag(ctx, fits)
        _gain(ctx, fits)
    _saturation(ctx)


def _fit_axis(ctx: Context, axis: str) -> dict | None:
    steps, cfg = ctx.run.steps, ctx.config["motors"]
    u, y = steps[f"commanded_{axis}_rate_rad_s"], steps[f"measured_{axis}_rate_rad_s"]
    finite = np.isfinite(u) & np.isfinite(y)
    dt = ctx.run.step_s
    segments = contiguous(finite, minimum=int(1.0/dt))
    if not segments or float(np.nanstd(u[finite])) < MIN_EXCITATION_RAD_S:
        ctx.skip(f"motors {axis}", "the commanded rate barely changed (nothing to identify)")
        return None
    options = dict(max_delay_s=cfg["fit_max_delay_s"], max_tau_s=cfg["fit_max_tau_s"],
                   tau_step_s=cfg["fit_tau_step_s"])
    u0, y0 = np.nan_to_num(u), np.nan_to_num(y)
    try:
        fit = fit_first_order_delay(u0, y0, dt, segments=segments, **options)
    except ValueError as error:
        ctx.skip(f"motors {axis}", str(error))
        return None
    if not fit.r2 >= cfg["fit_min_r2"]:
        ctx.skip(f"motors {axis}", f"first-order fit explains only {fit.r2:.0%} of the measured rate")
        return None
    # Quarters: the same fit on four consecutive parts of the run.
    parts = []
    total = sum(s.stop - s.start for s in segments)
    edges = np.cumsum([0] + [s.stop - s.start for s in segments])
    for q in range(QUARTERS):
        lo, hi = q*total/QUARTERS, (q + 1)*total/QUARTERS
        pieces = []
        for s, start in zip(segments, edges[:-1]):
            a, b = max(lo, start), min(hi, start + s.stop - s.start)
            if b - a >= 1.0/dt:
                pieces.append(slice(s.start + int(a - start), s.start + int(b - start)))
        if pieces and np.std(np.concatenate([u0[p] for p in pieces])) >= MIN_EXCITATION_RAD_S:
            try:
                parts.append(fit_first_order_delay(u0, y0, dt, segments=pieces, **options))
            except ValueError:
                pass
    z = ctx.z

    def interval(values, estimate):
        if len(values) < 3:
            return None
        se = float(np.std(values, ddof=1)) / math.sqrt(len(values))
        return (estimate - z*se, estimate + z*se)

    return {"fit": fit, "parts": len(parts),
            "tau_ci": interval([p.tau_s for p in parts], fit.tau_s),
            "delay_ci": interval([p.delay_s for p in parts], fit.delay_s),
            "gain_ci": interval([p.gain for p in parts], fit.gain)}


def _evidence(axis: str, f: dict) -> dict:
    fit = f["fit"]
    return {"axis": axis, "tau_s": r(fit.tau_s), "tau_ci_s": r(f["tau_ci"]), "delay_s": r(fit.delay_s),
            "delay_ci_s": r(f["delay_ci"]), "gain": r(fit.gain), "gain_ci": r(f["gain_ci"]),
            "r2": r(fit.r2), "samples": fit.n, "quarters_fitted": f["parts"]}


def _lag(ctx: Context, fits: dict) -> None:
    cfg = ctx.config["motors"]
    ctx.metrics["motors"] = {axis: _evidence(axis, f) for axis, f in fits.items()}
    best = None
    for axis, f in fits.items():
        fit = f["fit"]
        for name, value, ci in (("tau_s", fit.tau_s, f["tau_ci"]), ("delay_s", fit.delay_s, f["delay_ci"])):
            graded = ctx.grade(value, ci, cfg[name], fit.n)
            if graded is None:
                continue
            key = ({"problem": 2, "warning": 1}[graded[0]], {"high": 3, "medium": 2, "low": 1}[graded[1]])
            if best is None or key > best[0]:
                best = (key, graded, axis, name)
    if best is None:
        return
    _, graded, axis, name = best
    fit = fits[axis]["fit"]
    ctx.add("motors.lag", graded,
            f"The {axis} motor follows its commanded rate with a {fit.tau_s*1e3:.0f} ms time constant "
            f"after a {fit.delay_s*1e3:.0f} ms delay.",
            {**_evidence(axis, fits[axis]), "limiting": name}, ["motor_response"])


def _gain(ctx: Context, fits: dict) -> None:
    cfg = ctx.config["motors"]
    axis = min(fits, key=lambda a: fits[a]["fit"].gain)
    f = fits[axis]
    shortfall = 1 - f["fit"].gain
    ci = None if f["gain_ci"] is None else (1 - f["gain_ci"][1], 1 - f["gain_ci"][0])
    ctx.add("motors.gain", ctx.grade(shortfall, ci, cfg["gain_shortfall"], f["fit"].n),
            f"The {axis} motor reaches only {f['fit'].gain:.2f}x its commanded rate.",
            _evidence(axis, f), ["motor_response"])


def _saturation(ctx: Context) -> None:
    steps, run = ctx.run.steps, ctx.run
    tracking = steps["mode"] == "TRACKER"
    worst = None
    for axis in AXES:
        limit = float(run.recording["motors"][axis]["max_rate_rad_s"])
        u = steps[f"commanded_{axis}_rate_rad_s"]
        moving = tracking & np.isfinite(u) & (np.abs(u) > 1e-6)
        n = int(np.count_nonzero(moving))
        if n == 0:
            continue
        k = int(np.count_nonzero(moving & (np.abs(u) >= 0.98*limit)))
        if worst is None or k/n > worst[1]/worst[2]:
            worst = (axis, k, n, limit)
    if worst is None:
        ctx.skip("motors.saturation", "no tracking steps with a commanded rate")
        return
    axis, k, n, limit = worst
    fraction = k / n
    u = steps[f"commanded_{axis}_rate_rad_s"]
    at_limit = tracking & np.isfinite(u) & (np.abs(u) >= 0.98*limit)
    ctx.metrics.setdefault("motors", {})["saturation"] = {"axis": axis, "fraction": r(fraction),
                                                          "steps": n, "limit_rad_s": limit}
    ctx.add("motors.saturation",
            ctx.grade(fraction, wilson(k, n, ctx.z), ctx.config["motors"]["saturation_fraction"], n),
            f"The {axis} rate setpoint sat at the motor limit ({limit:.2f} rad/s) on {fraction:.0%} "
            "of the tracking steps.",
            {"axis": axis, "fraction": r(fraction), "steps_at_limit": k, "tracking_steps": n,
             "limit_rad_s": limit, "time_window_s": time_window(steps["sim_time_s"][at_limit])},
            ["motor_response"])
