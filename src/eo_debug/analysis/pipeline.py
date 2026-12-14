"""Analyse one `--debug-tracking` run: load, associate, check every link, rank.

`analyse(run_dir)` writes RUN_DIR/tracking_analysis/{findings.json, signals.csv,
measurements.csv, summary.txt, report.html} and returns the findings document
(`html=False` skips report.html). Checks run in
dependency order: tracker (sets the tracker scale), simulator, motors (motor
model), outcome (observed oscillation), controller (deadband against that
oscillation), loop (all of the above).
"""
from __future__ import annotations

import math
import shutil
from pathlib import Path
from typing import Any

from .associate import associate, join_measurements
from .checks import Context, controller, loop, motors, outcome, simulator, tracker
from .config import load_analysis_config
from .findings import SCHEMA_VERSION, rank, verdict, write_findings
from .load import RunRefused, load_run, recorded_towers
from .signals import write_signals
from .truth import FrameTree, camera_mounts

OUTPUT_DIR = "tracking_analysis"
CHECKS = (("tracker", tracker), ("simulator", simulator), ("motors", motors),
          ("outcome", outcome), ("controller", controller), ("loop", loop))


class AnalysisExists(FileExistsError):
    """RUN_DIR/tracking_analysis exists and --force was not given."""


def default_config_path() -> Path:
    from eo_runtime.paths import project_root
    return project_root() / "config" / "tracking_analysis.json"


def _key_metrics(ctx: Context) -> dict[str, Any]:
    m = ctx.metrics
    geometry = m.get("tracker_geometry", {})
    out = m.get("outcome", {})
    loop_metrics = m.get("loop", {})
    margins = {name: loop_metrics.get(name, {}).get("measured", {}).get("phase_margin_deg")
               for name in ("pan", "tilt") if name in loop_metrics}
    return {
        "tracked_target": ctx.association.tracked,
        "camera_fov_deg": geometry.get("actual_fov_deg"),
        "tracker_fov_used_deg": geometry.get("fov_used_deg"),
        "tracker_bias_px": [geometry.get("bias_x_px"), geometry.get("bias_y_px")] if geometry else None,
        "latency_p95_s": m.get("latency_s", {}).get("p95"),
        "true_error_rms_px": [out.get("rms_x_px"), out.get("rms_y_px")] if out else None,
        "oscillation_hz": (ctx.shared.get("oscillation") or {}).get("frequency_hz"),
        "phase_margin_deg": margins or None,
    }


def _explanations(ctx: Context) -> dict[str, str]:
    """Longer verdict sentences that join findings of several links."""
    explain = {}
    fov = next((f for f in ctx.findings if f.id == "tracker.fov_scale"), None)
    prediction = ctx.shared.get("loop_prediction")
    observed = ctx.shared.get("oscillation")
    if observed is not None and observed.get("forced_by_base"):
        observed = None
    if fov is not None:
        e = fov.evidence
        sentence = (f"the tracker used about {e['fov_used_deg']:.0f} deg FOV while camera "
                    f"{e['camera_id']} was at {e['actual_fov_deg']:.0f} deg; the effective loop gain is "
                    f"x{e['loop_gain_factor']:.2f}")
        if prediction is not None and math.isfinite(prediction["predicted_hz"]):
            sentence += f", which predicts a {prediction['predicted_hz']:.1f} Hz oscillation"
            if observed is not None:
                sentence += f" (observed: {observed['frequency_hz']:.1f} Hz)"
        explain["tracker.fov_scale"] = sentence + "."
    return explain


def analysis_version() -> str:
    try:
        from importlib.metadata import version
        package = version("eo-sensor-tower-sim")
    except Exception:       # not installed as a distribution
        package = "unknown"
    return f"schema {SCHEMA_VERSION}, eo-sensor-tower-sim {package}"


def _recording_health(recording: dict[str, Any]) -> dict[str, Any]:
    stats = recording.get("recording") or {}
    recorders = stats.get("recorders") or {}
    dropped = {name: int(r.get("dropped") or 0) for name, r in recorders.items()}
    return {"complete": stats.get("complete"), "dropped": sum(dropped.values()), "dropped_by_recorder": dropped}


def output_dir(run_dir: Path, tower: str | None = None) -> Path:
    """RUN/tracking_analysis for the first tower, RUN/tracking_analysis_<tower> for another."""
    if tower is not None:
        towers = list(recorded_towers(run_dir))
        if towers and tower != towers[0]:
            return Path(run_dir) / f"{OUTPUT_DIR}_{tower}"
    return Path(run_dir) / OUTPUT_DIR


def _context(run_dir: Path, config: dict[str, Any], target: str | None,
             tower: str | None = None) -> Context:
    """Load, associate and check one run in memory (nothing is written)."""
    run = load_run(run_dir, tower)
    try:
        tree = FrameTree.from_run(run.recording).for_tower(run.frame_prefix)
    except ValueError as error:
        raise RunRefused(str(error)) from error
    mounts = camera_mounts(tree)
    measurements = join_measurements(run)
    try:
        association = associate(run, measurements, run.truth, mounts, config, target)
    except ValueError as error:
        raise RunRefused(str(error)) from error
    ctx = Context(run, config, measurements, association, mounts, tree)
    for _, module in CHECKS:
        module.check(ctx)
    return ctx


def analyse(run_dir: Path, *, target: str | None = None, config_path: Path | None = None,
            force: bool = False, html: bool = True, compare: Path | None = None,
            compare_target: str | None = None, tower: str | None = None) -> dict[str, Any]:
    """`compare`: a second run (RUN_B), analysed in memory with the same configuration;
    its comparison goes into A's findings.json and report.html (nothing is written into B).
    `tower`: the tower to analyse (default: the first); RUN_B is read for the same tower."""
    run_dir = Path(run_dir)
    output = output_dir(run_dir, tower)
    if output.exists() and not force:
        raise AnalysisExists(f"{output} exists; pass --force to replace it")
    config_path = Path(config_path) if config_path is not None else default_config_path()
    config, config_sha = load_analysis_config(config_path)
    ctx = _context(run_dir, config, target, tower)
    run, association = ctx.run, ctx.association
    ctx_b = comparison = None
    if compare is not None:
        compare = Path(compare)
        if compare.resolve() == run_dir.resolve():
            raise RunRefused("--compare names the same run")
        try:
            ctx_b = _context(compare, config, compare_target, tower)
        except RunRefused as error:
            raise RunRefused(f"comparison run {compare}: {error}") from error
        from .compare import comparison as compare_runs
        comparison = compare_runs(ctx, run_dir, ctx_b, compare, config)
    summary = {"verdict": verdict(ctx.findings, _key_metrics(ctx), _explanations(ctx)),
               "metrics": ctx.metrics, "notes": run.notes}
    if association.tracked is None and summary["verdict"]["status"] != "problem":
        summary["verdict"]["status"] = "not_tracked"
        summary["verdict"]["sentence"] = (
            "No tracker measurement could be matched to a truth target, so only the simulator and "
            "motor checks ran" + ("; see the warnings." if summary["verdict"]["top_finding"] else
                                  "; they found no problem."))
    if html:
        from .report import echarts_path
        if not echarts_path().is_file():
            html = False
            run.notes.append(f"report.html not written: {echarts_path()} (vendored Apache ECharts) is missing")
    # Written whole into a temporary directory, then moved into place: an
    # interrupted analysis never leaves a partial tracking_analysis behind.
    final, output = output, run_dir / f".{output.name}.tmp"
    if output.exists():
        shutil.rmtree(output)
    output.mkdir(parents=True)
    rows = write_signals(output, ctx)
    identity = {"run_dir": str(run_dir.resolve()), "example": run.recording.get("example"),
                "tower": run.tower, "tower_option": tower,
                "controller": run.controller, "step_s": run.step_s,
                "tracked_target": association.tracked, "target_forced": association.forced,
                "loop_model": run.loop_model.source, "files": rows,
                "timing_profile": run.recording.get("timing_profile"),
                "duration_s": float(run.steps["sim_time_s"][-1]) if run.steps.rows else 0.0,
                "recording": _recording_health(run.recording), "analysis_version": analysis_version()}
    document = write_findings(output/"findings.json", run=identity, findings=ctx.findings, summary=summary,
                              skipped=ctx.skipped, config={"path": str(config_path), "sha256": config_sha,
                                                           "values": config}, comparison=comparison)
    text = summary_text(document)
    (output/"summary.txt").write_text(text, encoding="utf-8")
    if html:
        from .charts import chart_data
        from .report import REPORT_NAME, write_report
        write_report(output/REPORT_NAME, document, chart_data(ctx, document, compare=ctx_b))
    if final.exists():
        shutil.rmtree(final)
    output.rename(final)
    return document


def summary_text(document: dict[str, Any]) -> str:
    """The console summary: verdict, key metrics, findings, skipped checks."""
    v = document["verdict"]
    run = document["run"]
    lines = [f"Run: {run['run_dir']}" + (f" (tower {run['tower']})" if run.get("tower_option") else ""),
             f"Controller: {run['controller']} (loop model: {run['loop_model']}); "
             f"tracked target: {run['tracked_target'] or 'none'}"
             + (" (forced)" if run.get("target_forced") else ""),
             "", v["sentence"], ""]
    metrics = {k: val for k, val in v["key_metrics"].items() if val not in (None, [None, None])}
    if metrics:
        lines.append("Key metrics:")
        lines += [f"  {k}: {val}" for k, val in metrics.items()]
        lines.append("")
    findings = document["findings"]
    lines.append(f"Findings ({len(findings)}):" if findings else "Findings: none")
    for f in findings:
        lines.append(f"  [{f['severity']:<7} {f['confidence']:<6}] {f['id']}: {f['claim']}")
    if document["skipped_checks"]:
        lines += ["", "Skipped checks:"]
        lines += [f"  {s['check']}: {s['reason']}" for s in document["skipped_checks"]]
    if document["notes"]:
        lines += ["", "Notes:"] + [f"  {n}" for n in document["notes"]]
    if document.get("comparison"):
        from .compare import summary_lines
        lines += summary_lines(document["comparison"])
    return "\n".join(lines) + "\n"


__all__ = ["analyse", "summary_text", "AnalysisExists", "RunRefused", "OUTPUT_DIR", "rank"]
