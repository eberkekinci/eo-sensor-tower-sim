"""Loop link: predicted stability from the controller's loop_model() and the
measured tracker, motor and delay.

Per axis, near boresight, in discrete time at the physics step T (an
approximation: linear, rate and acceleration limits, deadband and integral
clamp ignored, the measurement treated as available every step):

- controller C(z) from loop_model(): "pid" exactly as eo_tracking.pid computes it,
      C = -[kp + ki T/(1 - z^-1) + kd (a/T)(1 - z^-1)/(1 - (1 - a) z^-1)],
      a = T/(derivative_filter_s + T),
  or the "linear" transfer function as given;
- plant P(z): the demanded bearing rate u, held over each step, through the
  motor (gain g, time constant tau_m, delay d = N T + delta from the motors
  check) into an integrator, discretised exactly (zero-order hold, fractional
  delay): x[k+1] = Phi x[k] + Gamma0 u[k-N] + Gamma1 u[k-N-1];
- measurement: tracker scale k (tracker geometry) and a delay of M whole steps.

L(z) = -k z^-M C(z) P(z). The phase margin is read at the gain crossover of
L(e^{jwT}); closed-loop poles are the roots of Dc Dp - k z^-M Nc Np. The delay
is bracketed: M = 0 and M = the median measurement age. With gyro compensation
the controller rotates the measurement to "now" with the camera's measured
rotation, so its own motion is fed back without the measurement delay (M = 0 is
then the estimate); without it the full age applies.

Findings: loop.low_phase_margin when the margin is low with an ideal tracker
(k = 1: the controller or plant); loop.tracker_gain_destabilizes when the ideal
margin is adequate but the measured tracker scale makes it low.
"""
from __future__ import annotations

import math
from typing import Any, Mapping

import numpy as np

from . import Context, r

AXES = (("pan", "x", 0), ("tilt", "y", 1))


# ------------------------------------------------------------------ models
def controller_polynomials(model: Mapping[str, Any], axis: int, step_s: float) -> tuple[np.ndarray, np.ndarray]:
    """(Nc, Dc) in powers of z^-1 for one axis, with the contract's sign (DC negative)."""
    if model["type"] == "pid":
        kp, ki, kd = (float(model[name][axis]) for name in ("kp", "ki", "kd"))
        a = step_s/(float(model["derivative_filter_s"]) + step_s)
        p = 1 - a
        one_minus = np.array([1.0, -1.0])
        pole = np.array([1.0, -p])
        if ki == 0:   # no integrator: keep the (1 - z^-1) factor out of both sides
            return -(kp*pole + kd*(a/step_s)*one_minus), pole
        dc = np.convolve(one_minus, pole)
        nc = -(kp*dc + ki*step_s*np.pad(pole, (0, 1)) + kd*(a/step_s)*np.convolve(one_minus, one_minus))
        return nc, dc
    axis_model = model["axes"][axis]
    return np.array(axis_model["num"], float), np.array(axis_model["den"], float)


def plant_polynomials(gain: float, tau_s: float, delay_s: float, step_s: float) -> tuple[np.ndarray, np.ndarray]:
    """(Np, Dp) in powers of z^-1: held bearing-rate demand -> bearing (exact ZOH)."""
    n = int(math.floor(delay_s/step_s + 1e-9))
    delta = delay_s - n*step_s
    T = step_s

    def integral(h: float) -> tuple[float, float]:
        """gain * integral_0^h e^{As} B ds: (bearing, rate) components."""
        if tau_s < 1e-6:
            return gain*h, 0.0
        e = math.exp(-h/tau_s)
        return gain*(h - tau_s*(1 - e)), gain*(1 - e)

    if tau_s < 1e-6:
        b, a = 0.0, 0.0
        g0 = (gain*(T - delta), 0.0)
        g1 = (gain*delta, 0.0)
    else:
        b = math.exp(-T/tau_s)
        a = tau_s*(1 - b)
        g0 = integral(T - delta)
        # Gamma1 = e^{A(T - delta)} * integral_0^delta: propagate the early part.
        i_bearing, i_rate = integral(delta)
        e = math.exp(-(T - delta)/tau_s)
        g1 = (i_bearing + tau_s*(1 - e)*i_rate, e*i_rate)
    num = np.zeros(n + 4)
    num[n + 1] += g0[0]
    num[n + 2] += -b*g0[0] + a*g0[1] + g1[0]
    num[n + 3] += -b*g1[0] + a*g1[1]
    den = np.convolve([1.0, -1.0], [1.0, -b])
    return np.trim_zeros(num, "b"), den


def loop_response(nc, dc, np_, dp, k: float, m: int, step_s: float, frequencies: int,
                  curve: dict[str, Any] | None = None) -> dict[str, Any]:
    """Crossover, phase margin, closed-loop poles and the least-damped pole frequency.
    With `curve` (a dict), also the open-loop response for the report: frequency_hz,
    magnitude_db and phase_deg."""
    num = k*np.convolve(np.pad(nc, (m, 0)), np_)          # z^-M Nc Np, times k
    den = np.convolve(dc, dp)
    # 1 + L = 0 with L = -num/den  ->  den - num = 0.
    size = max(num.size, den.size)
    characteristic = np.pad(den, (0, size - den.size)) - np.pad(num, (0, size - num.size))
    characteristic = np.trim_zeros(characteristic, "b")
    poles = np.roots(characteristic) if characteristic.size > 1 else np.array([])
    radius = float(np.max(np.abs(poles))) if poles.size else 0.0
    # The least-damped oscillatory mode: the complex pole pair closest to the unit circle.
    complex_poles = poles[np.abs(poles.imag) > 1e-9] if poles.size else poles
    if complex_poles.size:
        dominant = complex_poles[np.argmax(np.abs(complex_poles))]
        pole_hz = abs(float(np.angle(dominant)))/(2*math.pi*step_s)
    else:
        pole_hz = math.nan
    w = np.logspace(-2, math.log10(math.pi/step_s*0.999), frequencies)
    zinv = np.exp(-1j*w*step_s)
    L = -np.polyval(num[::-1], zinv)/np.polyval(den[::-1], zinv)
    magnitude = np.abs(L)
    phase = np.unwrap(np.angle(L))     # the margin is taken modulo 360 deg below
    if curve is not None:
        curve.update(frequency_hz=w/(2*math.pi), magnitude_db=20*np.log10(np.maximum(magnitude, 1e-300)),
                     phase_deg=np.degrees(phase))
    above = magnitude > 1
    crossings = np.flatnonzero(above[:-1] & ~above[1:])
    if crossings.size == 0:
        return {"stable": radius < 1 - 1e-9, "pole_radius": radius, "dominant_pole_hz": pole_hz,
                "crossover_hz": None, "phase_margin_deg": None}
    i = int(crossings[0])
    lm0, lm1 = math.log(magnitude[i]), math.log(magnitude[i + 1])
    t = lm0/(lm0 - lm1)
    wc = math.exp(math.log(w[i]) + t*(math.log(w[i + 1]) - math.log(w[i])))
    ph = phase[i] + t*(phase[i + 1] - phase[i])
    margin = math.degrees(ph) + 180.0
    margin = (margin + 180.0) % 360.0 - 180.0
    return {"stable": radius < 1 - 1e-9, "pole_radius": radius, "dominant_pole_hz": pole_hz,
            "crossover_hz": wc/(2*math.pi), "phase_margin_deg": margin}


# ------------------------------------------------------------------ check
def check(ctx: Context) -> None:
    run = ctx.run
    lm = run.loop_model
    if lm.model is None:
        ctx.skip("loop", lm.note or "the controller provides no loop_model()")
        return
    model, step_s = lm.model, float(lm.model["step_s"])
    cfg = ctx.config["loop"]
    notes = []
    k_tracker = ctx.shared.get("k_tracker")
    if k_tracker is None:
        k_tracker = (1.0, 1.0)
        notes.append("tracker scale unknown (no geometry fit): k = 1")
    fits = ctx.shared.get("motor_fits", {})
    steps = run.steps
    tracking = steps["mode"] == "TRACKER"
    ages = steps["measurement_age_s"][tracking]
    ages = ages[np.isfinite(ages)]
    if ages.size == 0:
        ctx.skip("loop", "no tracking steps with a held measurement (no delay estimate)")
        return
    age = float(np.median(ages))
    m = ctx.measurements
    gyro_share = float(np.mean(m.gyro_enabled[m.usable] == 1)) if np.any(m.usable) else 0.0
    if gyro_share >= 0.5:
        # The controller rotates the measurement to "now" with the measured camera
        # rotation: its own motion is fed back without the measurement's age (up
        # to one step of gyro sampling).
        delays = {"low": 0, "estimate": 0, "high": 1}
    else:
        delays = {"low": int(round(float(np.percentile(ages, 10))/step_s)),
                  "estimate": int(round(age/step_s)),
                  "high": int(round(float(np.percentile(ages, 90))/step_s))}
    results = {}
    for name, axis_label, index in AXES:
        fit = fits.get(name)
        if fit is None:
            gain, tau, delay = 1.0, 0.0, step_s
            notes.append(f"{name} motor not identified: g = 1, tau = 0, one-step delay assumed")
        else:
            gain, tau, delay = fit["fit"].gain, fit["fit"].tau_s, fit["fit"].delay_s
        nc, dc = controller_polynomials(model, index, step_s)
        np_, dp = plant_polynomials(gain, tau, delay, step_s)
        k = float(k_tracker[index])
        cases = {}
        for tracker_label, kk in (("ideal", 1.0), ("measured", abs(k))):
            for delay_label, mm in delays.items():
                label = tracker_label if delay_label == "estimate" else f"{tracker_label}_{delay_label}_delay"
                curve = {} if delay_label == "estimate" else None
                cases[label] = loop_response(nc, dc, np_, dp, kk, mm, step_s, int(cfg["frequencies"]), curve)
                if curve is not None:
                    ctx.chart("loop_bode", **{f"{name}_{tracker_label}": curve})
        results[name] = {"k_tracker": k, "motor": {"gain": gain, "tau_s": tau, "delay_s": delay}, "cases": cases}
    ctx.metrics["loop"] = {
        "model_source": lm.source, "measurement_age_s": r(age), "delay_steps": delays,
        "gyro_compensated_share": r(gyro_share), "notes": notes,
        **{name: {"k_tracker": r(res["k_tracker"], 5), "motor": {k: r(v) for k, v in res["motor"].items()},
                  **{label: {k: (r(v) if not isinstance(v, bool) else v) for k, v in case.items()}
                     for label, case in res["cases"].items()}}
           for name, res in results.items()}}
    levels = cfg["phase_margin_deg"]
    observed = ctx.shared.get("oscillation")
    if observed is not None and observed.get("forced_by_base"):
        observed = None           # the base's motion, not the loop's own

    def margin(case):
        if not case["stable"]:
            return -180.0
        return case["phase_margin_deg"] if case["phase_margin_deg"] is not None else 180.0

    def worst(label):
        return min(results, key=lambda n: margin(results[n]["cases"][label]))

    base = {"approximation": "linear, near boresight; rate/acceleration limits, deadband and integral "
                             "clamp ignored; measurement treated as updated every step",
            "measurement_age_s": r(age), "gyro_compensated_share": r(gyro_share), "model_source": lm.source,
            "observed_oscillation_hz": r(observed["frequency_hz"]) if observed else None, "notes": notes}
    # Controller or plant: margin with an ideal tracker.
    name = worst("ideal")
    cases = results[name]["cases"]
    estimate = margin(cases["ideal"])
    bracket = sorted((margin(cases["ideal_high_delay"]), margin(cases["ideal_low_delay"])))
    graded = ctx.grade(estimate, tuple(bracket), levels, ctx.min_samples, lower_is_worse=True)
    ctx.add("loop.low_phase_margin", graded,
            (f"With an ideal tracker the {name} loop has a {estimate:.0f} deg phase margin at "
             f"{cases['ideal']['crossover_hz'] or 0:.2f} Hz crossover (controller and plant alone)."
             if cases["ideal"]["stable"] else
             f"With an ideal tracker the {name} loop is predicted unstable (controller and plant alone)."),
            {**base, "axis": name, "phase_margin_deg": r(estimate), "bracket_deg": r(bracket),
             "crossover_hz": r(cases["ideal"]["crossover_hz"]),
             "predicted_oscillation_hz": r(cases["ideal"]["dominant_pole_hz"])}, ["loop_bode"])
    # Tracker scale: adequate ideal margin, low measured margin.
    name = worst("measured")
    res = results[name]
    cases = res["cases"]
    ideal, measured = margin(cases["ideal"]), margin(cases["measured"])
    if graded is None and abs(res["k_tracker"] - 1) > 0.02:
        bracket = sorted((margin(cases["measured_high_delay"]), margin(cases["measured_low_delay"])))
        found = ctx.grade(measured, tuple(bracket), levels, ctx.min_samples, lower_is_worse=True)
        if found is not None:
            predicted = cases["measured"]["dominant_pole_hz"]
            ctx.shared["loop_prediction"] = {"axis": name, "k": res["k_tracker"], "predicted_hz": predicted,
                                             "phase_margin_deg": measured}
            ctx.add("loop.tracker_gain_destabilizes", found,
                    f"The tracker's {res['k_tracker']:.2f}x bearing scale raises the {name} loop gain and cuts "
                    f"its phase margin from {ideal:.0f} deg (ideal tracker) to {measured:.0f} deg"
                    + (f"; the loop's least-damped mode is at {predicted:.2f} Hz." if math.isfinite(predicted) else "."),
                    {**base, "axis": name, "k_tracker": r(res["k_tracker"], 5), "ideal_margin_deg": r(ideal),
                     "measured_margin_deg": r(measured), "bracket_deg": r(bracket),
                     "predicted_oscillation_hz": r(predicted)}, ["loop_bode"])
