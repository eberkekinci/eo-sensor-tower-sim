"""Findings: one diagnosis each, ranked into a verdict and written to findings.json.

Severity says how much an effect matters (its size against the configured
tolerance); confidence says how sure the analysis is that it is real (its
confidence interval and the evidence behind it). See `grade`.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Mapping, Sequence

SCHEMA_VERSION = 1
LINKS = ("tracker", "simulator", "controller", "motors", "loop", "outcome")
SEVERITY_RANK = {"info": 1, "warning": 2, "problem": 3}
CONFIDENCE_RANK = {"low": 1, "medium": 2, "high": 3}

#: Every finding id the analyser can emit, by link (the oracle faults and validation matrix depend on these).
FINDING_IDS = {
    "tracker": ("tracker.sign_flip", "tracker.wrong_target", "tracker.target_switch",
                "tracker.capture_time_mismatch", "tracker.fov_claim_mismatch", "tracker.fov_scale",
                "tracker.axis_scale_mismatch", "tracker.lag", "tracker.latency_high", "tracker.bias",
                "tracker.noise", "tracker.ff_units", "tracker.ff_sign", "tracker.ff_scale",
                "tracker.ff_camera_rotation", "tracker.ff_lag", "tracker.refusals"),
    "simulator": ("simulator.metadata_fov_stale", "simulator.gyro_mismatch",
                  "simulator.encoder_mismatch"),
    "controller": ("controller.wrong_direction", "controller.errors", "controller.compensation_error",
                   "controller.deadband_limit_cycle", "controller.reset_storm", "controller.slow_call",
                   "controller.saturation"),
    "motors": ("motors.saturation", "motors.gain", "motors.lag"),
    "outcome": ("outcome.oscillation", "outcome.steady_offset", "outcome.slow_settling"),
    "loop": ("loop.tracker_gain_destabilizes", "loop.low_phase_margin"),
}
#: Every chart the report draws, by report section and in page order. A finding's
#: `charts` names the charts that show its evidence (report.html anchors).
CHARTS = {
    "outcome": ("true_error_timeseries", "true_error_spectrum"),
    "tracker": ("bearing_timeseries", "tracker_geometry_x", "tracker_geometry_y", "tracker_residuals",
                "latency_histogram", "capture_time_errors", "fov_timeline", "association_timeline",
                "feedforward_vs_true", "refusals_timeline"),
    "simulator": ("gyro_vs_truth", "encoder_vs_truth"),
    "controller": ("controller_output", "controller_terms", "compensation_error", "controller_direction",
                   "controller_call_time", "controller_events"),
    "motors": ("motor_response",),
    "loop": ("loop_bode",),
    # Only drawn with analyze_tracking.py --compare RUN_B (the page hides the section otherwise).
    "comparison": ("compare_true_error", "compare_true_error_spectrum"),
}
CHART_IDS = tuple(c for ids in CHARTS.values() for c in ids)
#: Within a link, ties rank by this order: causes before the symptoms they produce.
PRIORITY = {i: n for ids in FINDING_IDS.values() for n, i in enumerate(ids)}
#: Findings that describe an effect of other faults (limits reached, the outcome):
#: at equal severity and confidence, every cause ranks above them.
SYMPTOMS = frozenset({"controller.saturation", "motors.saturation", *FINDING_IDS["outcome"]})
ALL_IDS = frozenset(i for ids in FINDING_IDS.values() for i in ids)


@dataclass
class Finding:
    id: str
    link: str
    severity: str
    confidence: str
    claim: str
    evidence: dict[str, Any]
    charts: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.id not in ALL_IDS:
            raise ValueError(f"unknown finding id {self.id}")
        if self.link not in LINKS or not self.id.startswith(self.link + "."):
            raise ValueError(f"finding {self.id} has link {self.link}")
        if self.severity not in SEVERITY_RANK or self.confidence not in CONFIDENCE_RANK:
            raise ValueError(f"finding {self.id}: bad severity/confidence")
        unknown = [c for c in self.charts if c not in CHART_IDS]
        if unknown:
            raise ValueError(f"finding {self.id}: unknown chart ids {unknown}")

    @property
    def score(self) -> int:
        return SEVERITY_RANK[self.severity] * CONFIDENCE_RANK[self.confidence]


def grade(estimate: float, interval: tuple[float, float] | None, levels: Mapping[str, float], *,
          samples: int, min_samples: int, lower_is_worse: bool = False,
          two_sided: bool = False) -> tuple[str, str] | None:
    """(severity, confidence) of an effect, or None when it does not matter.

    `estimate` is the effect's size (e.g. FOV error in degrees) and `interval` its
    confidence interval. With `two_sided`, the size is |estimate|. Severity:
    the warning/problem level the estimate passes. Confidence: high when the whole
    interval is past the warning level and there are enough samples; medium when
    the estimate is past it and the interval is narrower than the warning level
    (or there are few samples); low otherwise.
    """
    if not math.isfinite(estimate):
        return None
    sign = -1.0 if lower_is_worse else 1.0
    if two_sided:
        size = abs(estimate)
        if interval is not None:
            lo, hi = interval
            near = 0.0 if lo <= 0.0 <= hi else min(abs(lo), abs(hi))
            far = max(abs(lo), abs(hi))
            interval = (near, far)
    else:
        size = estimate
    warning, problem = levels["warning"], levels["problem"]
    past = (lambda value, level: sign*value >= sign*level)
    if not past(size, warning) or (warning == problem == 0 and size == 0):
        return None
    severity = "problem" if past(size, problem) else "warning"
    if interval is None:
        return severity, "low" if samples < min_samples else "medium"
    lo, hi = sorted(interval)
    whole_past = past(lo, warning) if not lower_is_worse else past(hi, warning)
    if whole_past and samples >= min_samples:
        return severity, "high"
    width = hi - lo
    reference = abs(warning) if warning else abs(problem) or 1.0
    if width <= reference or samples < min_samples:
        return severity, "medium"
    return severity, "low"


def rank(findings: Sequence[Finding]) -> list[Finding]:
    """Most severe and most certain first; ties put causes before SYMPTOMS, then
    follow the link order of LINKS, then PRIORITY within a link."""
    order = {link: index for index, link in enumerate(LINKS)}
    return sorted(findings, key=lambda f: (-f.score, -SEVERITY_RANK[f.severity], f.id in SYMPTOMS,
                                           order[f.link], PRIORITY[f.id]))


def verdict(findings: Sequence[Finding], key_metrics: Mapping[str, Any],
            explain: Mapping[str, str] | None = None) -> dict[str, Any]:
    """The one-sentence conclusion: the top problem, or "No problem found"."""
    ranked = rank(findings)
    problems = [f for f in ranked if f.severity == "problem"]
    if problems:
        top = problems[0]
        symptom = None
        if top.id in SYMPTOMS:
            # A symptom is never the cause: name the strongest cause found (a warning
            # with at least medium confidence will do) and say how it shows.
            causes = [f for f in ranked if f.id not in SYMPTOMS and f.confidence != "low"]
            if causes:
                symptom, top = top, causes[0]
        sentence = (explain or {}).get(top.id) or top.claim
        text = f"Most likely cause: {sentence[0].lower()}{sentence[1:]}"
        if symptom is not None:
            text += f" It shows as: {symptom.claim[0].lower()}{symptom.claim[1:]}"
        return {"status": "problem", "top_finding": top.id, "symptom": symptom.id if symptom else None,
                "sentence": text, "key_metrics": dict(key_metrics)}
    warnings = [f for f in ranked if f.severity == "warning"]
    return {"status": "warning" if warnings else "ok",
            "top_finding": warnings[0].id if warnings else None,
            "sentence": "No problem found" + ("; see the warnings" if warnings else "") + ".",
            "key_metrics": dict(key_metrics)}


def _plain(value: Any) -> Any:
    """JSON-safe: NumPy scalars to Python, non-finite floats to null."""
    if isinstance(value, dict):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if hasattr(value, "item") and not isinstance(value, (str, bytes)):
        value = value.item()
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return value


def write_findings(path: Path, *, run: Mapping[str, Any], findings: Sequence[Finding],
                   summary: Mapping[str, Any], skipped: Sequence[Mapping[str, str]],
                   config: Mapping[str, Any], comparison: Mapping[str, Any] | None = None) -> dict[str, Any]:
    ranked = rank(findings)
    document = _plain({
        "schema_version": SCHEMA_VERSION,
        "run": dict(run),
        "verdict": summary["verdict"],
        "findings": [asdict(f) for f in ranked],
        "metrics": summary["metrics"],
        "skipped_checks": list(skipped),
        "notes": summary.get("notes", []),
        "config": dict(config),
        # Optional (schema 1, additive): analyze_tracking.py --compare RUN_B.
        **({"comparison": dict(comparison)} if comparison is not None else {}),
    })
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
    return document
