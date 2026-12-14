"""Outcome link: how well the tower actually kept the target where it aimed.

The true error is the tracked target's true bearing in the measuring camera on
every TRACKER step, minus the operator's aim offset (checks.step_truth), in
pixels of that camera. Per continuous tracking segment:

- oscillation: dominant Welch peak above `oscillation_min_hz`, its amplitude and
  the successive peak ratio of the band-passed error (sustained when the ratio
  is at least `sustained_decay_ratio`), confirmed and given an interval by
  separate windows of three cycles of `oscillation_min_hz` (10 s at 0.3 Hz);
  an oscillation the tower's base also turns at (gyro minus the tower's own
  joint rates, at boresight: the vehicle or a carrying tower), by at least the
  error's own amplitude, is reported as forced by the base, not as a loop
  oscillation;
- steady offset: median error after settling, block-bootstrap interval;
- settling: from acquisition until the error's envelope stays within the band
  (`settle_band_px`, or wider when the target's motion keeps the error moving) of
  its settled value for `settle_hold_s`.
"""
from __future__ import annotations

import math

import numpy as np

from ..estimators import block_bootstrap, contiguous, dominant_oscillation
from ..truth import apparent_rate, rays_from_angles
from . import Context, r, step_truth, time_window

WINDOW_S = 4.0


def check(ctx: Context) -> None:
    truth = step_truth(ctx)
    if truth is None:
        ctx.skip("outcome", "no tracked target")
        return
    cfg = ctx.config["outcome"]
    dt = ctx.run.step_s
    valid = truth["valid"]
    segments = contiguous(valid, minimum=int(round(cfg["min_segment_s"]/dt)))
    if not segments:
        ctx.skip("outcome", f"no continuous tracking segment of {cfg['min_segment_s']:g} s with truth")
        return
    px = {"x": truth["ex"]*truth["focal"], "y": truth["ey"]*truth["focal"]}
    use = np.zeros(valid.size, bool)
    for s in segments:
        use[s] = True
    ctx.metrics["outcome"] = {
        "tracking_s": r(float(np.count_nonzero(truth["tracking"]))*dt),
        "segments": len(segments),
        **{f"rms_{a}_px": r(float(np.sqrt(np.mean(v[use]**2)))) for a, v in px.items()},
        **{f"peak_{a}_px": r(float(np.max(np.abs(v[use])))) for a, v in px.items()},
    }
    ctx.chart("true_error_spectrum", segments=segments,
              window_s=max(WINDOW_S, 3/cfg["oscillation_min_hz"]))
    settled = _settling(ctx, px, segments)
    _steady_offset(ctx, px, settled)
    _oscillation(ctx, px, segments, truth)


def _settle_index(e: np.ndarray, band: float, hold: int) -> tuple[int | None, float]:
    """Where the acquisition transient has died out: the first index from which
    the error's envelope (a forward moving maximum over 4 x `hold` samples of
    |e - settled value|) is within the band. A later excursion (the tracker's point
    wandering on the target) does not reopen it.

    The settled value is the median of the segment's last half, the band `band`,
    or 1.5x that half's own 95th-percentile spread when the target's motion keeps
    the error moving more than `band`.
    """
    tail = e[e.size//2:]
    final = float(np.median(tail))
    band = max(band, 1.5*float(np.percentile(np.abs(tail - final), 95)))
    deviation = np.abs(e - final)
    window = max(1, 4*hold)
    if e.size < window:
        return None, band
    # Forward moving maximum: envelope[i] = max(deviation[i:i + window]).
    from numpy.lib.stride_tricks import sliding_window_view
    envelope = sliding_window_view(deviation, window).max(axis=1)
    inside = np.flatnonzero(envelope <= band)
    return (int(inside[0]) if inside.size else None), band


def _settling(ctx: Context, px, segments) -> list[slice]:
    cfg = ctx.config["outcome"]
    dt = ctx.run.step_s
    hold = int(round(cfg["settle_hold_s"]/dt))
    times, settled, bands, windows = [], [], [], []
    for s in segments:
        worst = 0
        ok = True
        for e in px.values():
            index, band = _settle_index(e[s], cfg["settle_band_px"], hold)
            bands.append(band)
            if index is None:
                ok = False
                break
            worst = max(worst, index)
        if not ok:
            times.append(math.inf)
            windows.append((s.start, s.stop - 1))
            continue
        times.append(worst*dt)
        windows.append((s.start, min(s.stop - 1, s.start + worst + int(round(2.0/dt)))))
        settled.append(slice(s.start + worst, s.stop))
    ctx.shared["settled"] = settled
    ctx.metrics.setdefault("outcome", {})["settling_s"] = [r(t) for t in times]
    n = len(times)
    median = float(np.median(times))
    # Most segments never settling counts as far past the problem level.
    cap = 10*cfg["settling_s"]["problem"]
    estimate = median if math.isfinite(median) else cap
    # Each acquisition's settling time is measured exactly; confidence comes from
    # how consistently the acquisitions agree (the interval spans all of them).
    capped = [min(t, cap) for t in times]
    slowest = windows[int(np.argmax(capped))]
    clock = ctx.run.steps["sim_time_s"]
    ctx.add("outcome.slow_settling",
            ctx.grade(estimate, (min(capped), max(capped)), cfg["settling_s"], ctx.min_samples),
            (f"After acquisition the true error took {median:.1f} s to settle within "
             if math.isfinite(median) else "After most acquisitions the true error never settled within ")
            + f"{max(bands):.1f} px of its settled value (median of {n} acquisition(s)).",
            {"settling_s": [r(t) for t in times], "band_px": r(max(bands)),
             "configured_band_px": cfg["settle_band_px"],
             "never_settled": sum(1 for t in times if not math.isfinite(t)),
             "time_window_s": time_window(clock[list(slowest)])}, ["true_error_timeseries"])
    return settled


def _steady_offset(ctx: Context, px, settled: list[slice]) -> None:
    cfg = ctx.config["outcome"]
    if not settled:
        ctx.skip("outcome.steady_offset", "no segment settled")
        return
    index = np.concatenate([np.arange(s.start, s.stop) for s in settled])
    results = {}
    for axis, e in px.items():
        values = e[index]
        median = float(np.median(values))
        try:
            ci = block_bootstrap(lambda v: float(np.median(v)), [values], block=max(25, values.size // 40),
                                 resamples=ctx.config["statistics"]["bootstrap_resamples"])
        except ValueError:
            ci = None
        results[axis] = (median, ci, values.size)
    ctx.metrics.setdefault("outcome", {})["steady_offset_px"] = {a: r(v[0]) for a, v in results.items()}
    finite = {a: e[index][np.isfinite(e[index])] for a, e in px.items()}
    ctx.metrics["outcome"]["settled_rms_px"] = {a: r(float(np.sqrt(np.mean(v**2)))) if v.size else None
                                                for a, v in finite.items()}
    axis = max(results, key=lambda a: abs(results[a][0]))
    median, ci, n = results[axis]
    ctx.add("outcome.steady_offset",
            ctx.grade(median, ci, cfg["steady_offset_px"], n, two_sided=True),
            f"Once settled, the target sat {median:+.1f} px off the aim point on {axis} (median).",
            {"axis": axis, "median_px": r(median), "median_ci_px": r(ci) if ci else None,
             "other_axis_px": r(results["y" if axis == "x" else "x"][0]),
             "time_window_s": time_window(ctx.run.steps["sim_time_s"][[settled[0].start, settled[-1].stop - 1]])},
            ["true_error_timeseries"])


def _oscillation(ctx: Context, px, segments, truth) -> None:
    cfg = ctx.config["outcome"]
    dt = ctx.run.step_s
    fs = 1/dt
    # Windows long enough to resolve the lowest frequency of interest (3 cycles).
    window_s = max(WINDOW_S, 3/cfg["oscillation_min_hz"])
    window = int(round(window_s*fs))
    best = None
    for axis, e in px.items():
        for s in segments:
            x = e[s] - np.median(e[s])
            osc = dominant_oscillation(x, fs, segment_s=window_s, min_hz=cfg["oscillation_min_hz"])
            if osc is None:
                continue
            if best is None or osc.amplitude > best[0].amplitude:
                best = (osc, axis, s)
    if best is None:
        ctx.skip("outcome.oscillation", "segments too short for a spectrum")
        return
    osc, axis, s = best
    x = px[axis][s] - np.median(px[axis][s])
    amplitudes = []
    for start in range(0, x.size - window + 1, window):
        w = dominant_oscillation(x[start:start + window], fs, segment_s=window_s,
                                 min_hz=max(cfg["oscillation_min_hz"], osc.frequency_hz*0.7),
                                 max_hz=osc.frequency_hz*1.3)
        if w is not None:
            amplitudes.append(w.amplitude)
    ci = None
    if len(amplitudes) >= 2:
        se = float(np.std(amplitudes, ddof=1))/math.sqrt(len(amplitudes))
        ci = (osc.amplitude - ctx.z*se, osc.amplitude + ctx.z*se)
    sustained = osc.decay_ratio >= cfg["sustained_decay_ratio"]
    focal = float(np.nanmedian(truth["focal"][s]))
    base = _base_motion(ctx, axis, s, osc.frequency_hz, window_s)
    # Forced: the base turns at the error's frequency by at least the error's own
    # amplitude, so the tower is rejecting a disturbance, not ringing by itself.
    forced = base is not None and base["angle_rad"] >= osc.amplitude/focal
    shared = {"axis": axis, "frequency_hz": osc.frequency_hz, "amplitude_px": osc.amplitude,
              "amplitude_rad": osc.amplitude/focal, "sustained": sustained,
              "decay_ratio": osc.decay_ratio, "band_fraction": osc.band_fraction, "forced_by_base": forced}
    ctx.metrics.setdefault("outcome", {})["oscillation"] = {k: r(v) if not isinstance(v, (bool, str)) else v
                                                            for k, v in shared.items()}
    evidence = {"axis": axis, "frequency_hz": r(osc.frequency_hz), "amplitude_px": r(osc.amplitude),
                "amplitude_ci_px": r(ci) if ci else None, "decay_ratio": r(osc.decay_ratio),
                "log_decrement": r(osc.log_decrement), "band_fraction": r(osc.band_fraction),
                "peaks": osc.peaks, "windows": len(amplitudes), "forced_by_base": forced,
                "time_window_s": time_window(ctx.run.steps["sim_time_s"][[s.start, s.stop - 1]])}
    if base is not None:
        rejected = 1 - (osc.amplitude/focal)/base["angle_rad"] if forced else None
        evidence["base_motion"] = {"frequency_hz": r(base["frequency_hz"]),
                                   "angle_amplitude_deg": r(math.degrees(base["angle_rad"])),
                                   "rejected_share": r(rejected)}
        ctx.metrics["outcome"]["oscillation"]["base_motion"] = evidence["base_motion"]
    ctx.chart("true_error_spectrum", oscillation_segment=s, oscillation_axis=axis)
    if not sustained:
        ctx.metrics["outcome"]["oscillation"]["note"] = "decaying (not sustained)"
        return
    if len(amplitudes) < 2:
        ctx.metrics["outcome"]["oscillation"]["note"] = "not confirmed by two separate windows"
        return
    graded = ctx.grade(osc.amplitude, ci, cfg["oscillation_amplitude_px"], len(amplitudes)*window)
    if graded is not None:
        ctx.shared["oscillation"] = {**shared, "graded": graded}
    claim = (f"The true error oscillates at {osc.frequency_hz:.2f} Hz with {osc.amplitude:.1f} px amplitude "
             f"on {axis} (sustained: peak ratio {osc.decay_ratio:.2f}).")
    if forced:
        claim += (f" The tower's base turns at {base['frequency_hz']:.2f} Hz by "
                  f"{math.degrees(base['angle_rad']):.2f} deg (vehicle or carrying tower) and the tower removes "
                  f"{rejected:.0%} of it: a disturbance it follows, not a loop oscillation.")
    ctx.add("outcome.oscillation", graded, claim, evidence, ["true_error_spectrum", "true_error_timeseries"])


def _base_motion(ctx: Context, axis: str, s: slice, frequency_hz: float,
                 window_s: float) -> dict[str, float] | None:
    """The base's rotation the tower sees on `axis` near `frequency_hz` (within
    10%): the gyro minus the tower's own joint rates as a bearing rate at
    boresight, its frequency and angle amplitude (rad). None without a peak there."""
    steps = ctx.run.steps
    names = [f"gyro_{a}_rad_s" for a in "xyz"]
    if any(name not in steps for name in names):
        return None
    tilt, pan_rate, tilt_rate = (steps[n][s] for n in ("tilt_rad", "joint_pan_rate_rad_s", "joint_tilt_rate_rad_s"))
    omega = (np.stack([steps[n][s] for n in names], axis=1)
             - np.stack([-np.sin(tilt)*pan_rate, tilt_rate, np.cos(tilt)*pan_rate], axis=1))
    finite = np.isfinite(omega).all(axis=1)
    if np.count_nonzero(finite) < 0.9*finite.size:
        return None
    zeros = np.zeros(finite.size)
    ux, uy = apparent_rate(rays_from_angles(zeros, zeros), np.where(finite[:, None], omega, 0.0))
    rate = ux if axis == "x" else uy
    found = dominant_oscillation(rate - np.median(rate), 1/ctx.run.step_s, segment_s=window_s,
                                 min_hz=0.9*frequency_hz, max_hz=1.1*frequency_hz)
    if found is None:
        return None
    return {"frequency_hz": found.frequency_hz, "angle_rad": found.amplitude/(2*math.pi*found.frequency_hz)}
