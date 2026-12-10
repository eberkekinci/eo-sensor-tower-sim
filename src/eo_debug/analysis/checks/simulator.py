"""Simulator link: the tower's own sensors against truth.

- Payload gyro (steps.csv gyro_*, payload_imu axes) against the sensor head's
  angular velocity from consecutive truth rows: per-axis robust fit
  gyro = s * true + b. The gyro sample a step holds may be a step or two old, so
  the best of lags 0..2 steps is used.
- Joint encoders (pan_rad, tilt_rad) against the truth sensor-head attitude in
  the vehicle frame: the rotation between the frame tree's prediction from the
  encoder angles and the truth, in milliradians.

A mismatch here is the simulator (or its sensor models), not the tracker or the
controller; both checks use only truth and tower data.
"""
from __future__ import annotations

import math

import numpy as np

from ..estimators import block_bootstrap, robust_line
from ..truth import rotation_vector
from . import Context, r, step_rows

GYRO_LAGS = range(0, 3)
MIN_GYRO_SPAN_RAD_S = 0.02     # 5-95 % range of the true rate needed to judge a scale


def check(ctx: Context) -> None:
    gyro(ctx)
    encoders(ctx)


def _head_rates(ctx: Context, rows: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Head angular velocity over (row-1, row] in payload_imu axes (rad/s), and validity."""
    truth = ctx.run.truth
    valid = (rows >= 1) & (rows < truth.count)
    now, before = np.where(valid, rows, 1), np.where(valid, rows - 1, 0)
    delta = np.einsum("nji,njk->nik", truth.head_rotation[before], truth.head_rotation[now])
    omega = rotation_vector(delta) / truth.step_s
    if "payload_imu" in ctx.tree.frames:
        _, mount = ctx.tree.relative("payload_imu", "sensor_head")
        omega = omega @ mount        # head axes -> imu axes: R^T w, row-vector form
    return omega, valid


def gyro(ctx: Context) -> None:
    run = ctx.run
    steps = run.steps
    names = ("gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s")
    if run.truth.head_rotation is None or not all(n in steps for n in names):
        ctx.skip("simulator.gyro_mismatch", "no sensor-head truth or no gyro columns")
        return
    measured = np.stack([steps[n] for n in names], axis=1)
    rows = step_rows(run)
    best = None
    for lag in GYRO_LAGS:
        true, valid = _head_rates(ctx, rows - lag)
        use = valid & np.all(np.isfinite(measured), axis=1)
        if np.count_nonzero(use) < ctx.min_samples:
            continue
        residual = float(np.median(np.abs(measured[use] - true[use])))
        if best is None or residual < best[0]:
            best = (residual, lag, true, use)
    if best is None:
        ctx.skip("simulator.gyro_mismatch", "too few steps with a gyro sample and truth")
        return
    _, lag, true, use = best
    z = ctx.z
    cfg = ctx.config["simulator"]
    axes = {}
    for index, axis in enumerate("xyz"):
        x, y = true[use, index], measured[use, index]
        span = float(np.percentile(x, 95) - np.percentile(x, 5))
        if span >= MIN_GYRO_SPAN_RAD_S:
            fit = robust_line(x, y)
            axes[axis] = {"scale": fit.slope, "scale_ci": fit.slope_ci(z), "bias": fit.intercept,
                          "bias_ci": fit.intercept_ci(z), "noise": fit.residual_std, "span": span, "n": fit.n}
        else:   # too little rotation to judge a scale: bias only (scale taken as 1)
            fit = robust_line(x, y, fixed_slope=1.0)
            axes[axis] = {"scale": None, "scale_ci": None, "bias": fit.intercept,
                          "bias_ci": fit.intercept_ci(z), "noise": fit.residual_std, "span": span, "n": fit.n}
    ctx.chart("gyro_vs_truth", use=use, true=true, measured=measured, lag_steps=lag)
    ctx.metrics["gyro"] = {"lag_steps": lag, **{a: {k: r(v) for k, v in d.items()} for a, d in axes.items()}}
    charts = ["gyro_vs_truth"]
    scaled = {a: d for a, d in axes.items() if d["scale"] is not None}
    findings = []
    if scaled:
        axis = max(scaled, key=lambda a: abs(scaled[a]["scale"] - 1))
        d = scaled[axis]
        lo, hi = d["scale_ci"]
        graded = ctx.grade(d["scale"] - 1, (lo - 1, hi - 1), cfg["gyro_scale_error"], d["n"], two_sided=True)
        if graded is not None:
            findings.append((graded, f"The payload gyro reads {d['scale']:.3f}x the sensor head's true "
                                     f"rotation rate about {axis}.",
                             {"axis": axis, "scale": r(d["scale"], 5), "scale_ci": r([lo, hi], 5)}))
    axis = max(axes, key=lambda a: abs(axes[a]["bias"]))
    d = axes[axis]
    graded = ctx.grade(d["bias"], d["bias_ci"], cfg["gyro_bias_rad_s"], d["n"], two_sided=True)
    if graded is not None:
        findings.append((graded, f"The payload gyro has a {d['bias']*1e3:+.1f} mrad/s bias about {axis}.",
                         {"axis": axis, "bias_rad_s": r(d["bias"]), "bias_ci_rad_s": r(list(d["bias_ci"]))}))
    if findings:   # one finding: the worse of scale and bias, the other as evidence
        findings.sort(key=lambda f: ({"problem": 2, "warning": 1}[f[0][0]],
                                     {"high": 3, "medium": 2, "low": 1}[f[0][1]]), reverse=True)
        graded, claim, evidence = findings[0]
        ctx.add("simulator.gyro_mismatch", graded, claim,
                {**evidence, "lag_steps": lag, "also": [f[2] for f in findings[1:]]}, charts)


def encoders(ctx: Context) -> None:
    run = ctx.run
    truth = run.truth
    steps = run.steps
    if truth.head_rotation is None or truth.vehicle_rotation is None:
        ctx.skip("simulator.encoder_mismatch", "no vehicle or sensor-head truth")
        return
    if ctx.tree.mount_joints and run.mount_angles is None:
        ctx.skip("simulator.encoder_mismatch", "the tower rides another tower whose joint angles were not recorded")
        return
    mount = run.mount_angles or {}
    rows = step_rows(run)
    use = (rows >= 0) & (rows < truth.count) & np.isfinite(steps["pan_rad"]) & np.isfinite(steps["tilt_rad"])
    for angles in mount.values():
        use &= np.isfinite(angles)
    n = int(np.count_nonzero(use))
    if n < ctx.min_samples:
        ctx.skip("simulator.encoder_mismatch", "too few steps with encoder angles and truth")
        return
    rr = rows[use]
    predicted = ctx.tree.head_in_vehicle(steps["pan_rad"][use], steps["tilt_rad"][use],
                                         {name: angles[use] for name, angles in mount.items()})
    actual = np.einsum("nji,njk->nik", truth.vehicle_rotation[rr], truth.head_rotation[rr])
    error = rotation_vector(np.einsum("nji,njk->nik", predicted, actual))   # in predicted head axes
    size = np.linalg.norm(error, axis=1) * 1e3
    order = np.argsort(rr)
    size_t = size[order]
    median = float(np.median(size_t))
    try:
        ci = block_bootstrap(lambda v: float(np.median(v)), [size_t], block=max(10, n // 40),
                             resamples=ctx.config["statistics"]["bootstrap_resamples"])
    except ValueError:
        ci = None
    mean_vector = error.mean(axis=0) * 1e3
    ctx.chart("encoder_vs_truth", use=use, error_mrad=size)
    ctx.metrics["encoders"] = {"median_error_mrad": r(median), "p95_error_mrad": r(float(np.percentile(size, 95))),
                               "max_error_mrad": r(float(size.max())), "mean_error_vector_mrad": r(list(mean_vector)),
                               "steps": n}
    ctx.add("simulator.encoder_mismatch",
            ctx.grade(median, ci, ctx.config["simulator"]["encoder_error_mrad"], n),
            f"The joint encoders disagree with the sensor head's true attitude by {median:.1f} mrad "
            f"(median; {math.degrees(median/1e3):.2f} deg).",
            {"median_mrad": r(median), "median_ci_mrad": r(list(ci)) if ci else None,
             "mean_error_vector_mrad": r(list(mean_vector)), "steps": n}, ["encoder_vs_truth"])
