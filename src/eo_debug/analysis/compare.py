"""Compare two analysed runs: your tracker against the oracle, or two track controllers.

`analyze_tracking.py RUN_A --compare RUN_B` analyses B in memory with the same
configuration (nothing is written into B) and adds `comparison` to A's
findings.json and a comparison section to A's report.html.

The kind of comparison follows from what differs: different track controllers
(class or settings file) make it a controller swap; otherwise it is a tracker
swap. B counts as the oracle when B/oracle/oracle_run.json exists and records no
faults (the oracle tracker run with `--output RUN_B/oracle`). The verdict names the side of the
loop a difference points to, never a finding id: a symptom present with the
oracle too is on the tower side.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from .checks import Context
from .findings import verdict

ORACLE_RECORD = Path("oracle") / "oracle_run.json"
#: Metrics shown side by side (key, label, unit) in summary.txt and report.html.
ROWS = (("controller", "Track controller", ""), ("tracker", "Tracker", ""),
        ("true_error_rms_px", "True error RMS x, y", "px"), ("true_error_peak_px", "True error peak x, y", "px"),
        ("settled_rms_px", "Settled true error RMS x, y", "px"),
        ("oscillation_hz", "Oscillation frequency", "Hz"), ("oscillation_amplitude_px", "Oscillation amplitude", "px"),
        ("tracker_fov_used_deg", "FOV the tracker used", "deg"), ("camera_fov_deg", "Camera FOV", "deg"),
        ("latency_p95_s", "Latency p95", "s"), ("controller_saturated_fraction", "Controller saturated", "share"),
        ("motor_saturation_fraction", "Motors at their limit", "share"), ("verdict", "Verdict", ""))


def oracle_record(run_dir: Path) -> dict[str, Any] | None:
    path = Path(run_dir) / ORACLE_RECORD
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _pair(a: Any, b: Any) -> list[Any] | None:
    return None if a is None and b is None else [a, b]


def _fault_text(value: Any) -> str:
    if isinstance(value, (list, tuple)):
        return ",".join(_fault_text(v) for v in value)
    if isinstance(value, float):
        return f"{value:g}"
    return str(value)


def summarise(ctx: Context, run_dir: Path) -> dict[str, Any]:
    """The compared quantities of one analysed run."""
    m, run = ctx.metrics, ctx.run
    out, geo = m.get("outcome", {}), m.get("tracker_geometry", {})
    settled = out.get("settled_rms_px") or {}
    osc = ctx.shared.get("oscillation")
    oracle = oracle_record(run_dir)
    settings = (run.recording.get("track_controller") or {}).get("settings")
    top = verdict(ctx.findings, {})
    return {
        "run_dir": str(Path(run_dir).resolve()), "world": run.recording.get("example"),
        "timing_profile": run.recording.get("timing_profile"), "controller": run.controller,
        # The oracle without faults: the reference a swap test compares against.
        "controller_settings": settings, "oracle": oracle is not None and not oracle.get("faults"),
        "tracker": ("oracle" + (" with " + ", ".join(f"{k}={_fault_text(v)}" for k, v in oracle["faults"].items())
                                if oracle.get("faults") else "")) if oracle else "not the oracle",
        "tracked_target": ctx.association.tracked,
        "true_error_rms_px": _pair(out.get("rms_x_px"), out.get("rms_y_px")),
        "true_error_peak_px": _pair(out.get("peak_x_px"), out.get("peak_y_px")),
        "settled_rms_px": _pair(settled.get("x"), settled.get("y")),
        "oscillation_hz": osc["frequency_hz"] if osc else None,
        "oscillation_amplitude_px": osc["amplitude_px"] if osc else None,
        "camera_fov_deg": geo.get("actual_fov_deg"), "tracker_fov_used_deg": geo.get("fov_used_deg"),
        "latency_p95_s": m.get("latency_s", {}).get("p95"),
        "controller_saturated_fraction": m.get("controller", {}).get("saturated_fraction"),
        "motor_saturation_fraction": (m.get("motors", {}).get("saturation") or {}).get("fraction"),
        "verdict": top["status"] + (f" ({top['top_finding']})" if top.get("top_finding") else ""),
        "top_finding": top.get("top_finding"),
    }


def _worst(pair: list[Any] | None) -> float | None:
    values = [v for v in (pair or []) if isinstance(v, (int, float)) and math.isfinite(v)]
    return max(values) if values else None


def judge(a: dict[str, Any], b: dict[str, Any], *, settle_band_px: float) -> dict[str, Any]:
    """Kind, verdict line, every difference that matters, and warnings."""
    warnings = []
    for key, what in (("world", "world"), ("timing_profile", "timing profile")):
        if a.get(key) != b.get(key):
            warnings.append(f"The runs differ in {what} ({a.get(key)} vs {b.get(key)}); the comparison may mislead.")
    if a.get("tracked_target") != b.get("tracked_target"):
        warnings.append(f"The runs tracked different targets ({a.get('tracked_target')} vs {b.get('tracked_target')}).")
    controller_swap = (a.get("controller") != b.get("controller")
                       or a.get("controller_settings") != b.get("controller_settings"))
    kind = "controller" if controller_swap else "tracker"
    if controller_swap:
        name_a, name_b = f"A ({a.get('controller')})", f"B ({b.get('controller')})"
        only_a, both = "controller-side cause: A's controller", "not the controller: both controllers show it"
        only_b = "controller-side cause: B's controller"
        if a.get("oracle") != b.get("oracle"):
            warnings.append("The runs also used different trackers; only one thing should change between them.")
    else:
        name_a = "A"
        name_b = "B (oracle)" if b.get("oracle") else "B"
        if b.get("oracle"):
            only_a, both = "tracker-side cause", "tower-side cause (controller, motors or loop): the oracle shows it too"
            only_b = "B is worse with the oracle: check that the runs are comparable"
        else:
            only_a, both, only_b = "the trackers differ", "both runs show it", "the trackers differ"
    statements = []
    fa, fb = a.get("oscillation_hz"), b.get("oscillation_hz")
    if fa and not fb:
        statements.append(f"Oscillation {fa:.1f} Hz in {name_a}, none in {name_b}: {only_a}.")
    elif fb and not fa:
        statements.append(f"No oscillation in {name_a}, {fb:.1f} Hz in {name_b}: {only_b}.")
    elif fa and fb:
        statements.append(f"Oscillation in {name_a} ({fa:.1f} Hz) and in {name_b} ({fb:.1f} Hz): {both}.")
    ea, eb = _worst(a.get("settled_rms_px")), _worst(b.get("settled_rms_px"))
    if ea is not None and eb is not None:
        bad_a, bad_b = ea > settle_band_px, eb > settle_band_px
        text = f"settled true error {ea:.1f} px RMS in {name_a}, {eb:.1f} px in {name_b}"
        if bad_a and not bad_b:
            statements.append(f"Larger {text}: {only_a}.")
        elif bad_b and not bad_a:
            statements.append(f"Larger settled true error in {name_b} ({eb:.1f} px RMS) than in {name_a} "
                              f"({ea:.1f} px): {only_b}.")
        elif bad_a and bad_b:
            statements.append(f"Large {text}: {both}.")
    if statements:
        line = statements[0]
    elif ea is not None and eb is not None:
        line = (f"No difference that matters: settled true error {ea:.1f} px RMS in {name_a}, "
                f"{eb:.1f} px in {name_b}, no oscillation in either.")
    else:
        line = "Not comparable: a run has no settled tracking with truth."
    if a.get("top_finding") != b.get("top_finding"):
        line += (f" The analysis of A names {a.get('top_finding') or 'no problem'}; "
                 f"of {name_b}, {b.get('top_finding') or 'no problem'}.")
    return {"kind": kind, "verdict": line, "statements": statements, "warnings": warnings}


def comparison(ctx_a: Context, run_a: Path, ctx_b: Context, run_b: Path, config: dict[str, Any]) -> dict[str, Any]:
    a, b = summarise(ctx_a, run_a), summarise(ctx_b, run_b)
    return {"run_b": b["run_dir"], **judge(a, b, settle_band_px=config["outcome"]["settle_band_px"]),
            "a": a, "b": b}


def _text(value: Any, unit: str) -> str:
    if value is None:
        return "—"
    if isinstance(value, list):
        return ", ".join(_text(v, "") for v in value) + (f" {unit}" if unit else "")
    if isinstance(value, float):
        return f"{value:.3g}" + (f" {unit}" if unit else "")
    return str(value) + (f" {unit}" if unit and not isinstance(value, str) else "")


def summary_lines(comparison_doc: dict[str, Any]) -> list[str]:
    c = comparison_doc
    lines = ["", f"Comparison ({c['kind']} swap) with B = {c['run_b']}:", f"  {c['verdict']}"]
    lines += [f"  Warning: {w}" for w in c["warnings"]]
    for key, label, unit in ROWS:
        lines.append(f"  {label:30} A: {_text(c['a'].get(key), unit):28} B: {_text(c['b'].get(key), unit)}")
    return lines
