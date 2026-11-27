"""One module per link of the track loop. Each `check(ctx)` adds findings, metrics
and skipped-check reasons to the shared Context."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping

import numpy as np

from ..findings import CHART_IDS, Finding, grade


@dataclass
class Context:
    run: Any
    config: Mapping[str, Any]
    measurements: Any
    association: Any
    mounts: Mapping[int, Any]
    tree: Any
    findings: list[Finding] = field(default_factory=list)
    metrics: dict[str, Any] = field(default_factory=dict)
    skipped: list[dict[str, str]] = field(default_factory=list)
    shared: dict[str, Any] = field(default_factory=dict)   # results later checks reuse
    charts: dict[str, dict[str, Any]] = field(default_factory=dict)   # chart data for report.html

    @property
    def z(self) -> float:
        level = self.config["statistics"]["confidence_level"]
        return _normal_quantile(0.5 + level/2)

    @property
    def min_samples(self) -> int:
        return int(self.config["statistics"]["min_samples"])

    def skip(self, check: str, reason: str) -> None:
        self.skipped.append({"check": check, "reason": reason})

    def add(self, finding_id: str, graded: tuple[str, str] | None, claim: str,
            evidence: Mapping[str, Any], charts: list[str]) -> Finding | None:
        if graded is None:
            return None
        severity, confidence = graded
        finding = Finding(finding_id, finding_id.split(".")[0], severity, confidence, claim,
                          dict(evidence), list(charts))
        self.findings.append(finding)
        return finding

    def chart(self, chart_id: str, **data: Any) -> None:
        """Keep arrays a check fitted or derived, so the report's chart shows exactly
        the samples behind the finding (not written to findings.json)."""
        if chart_id not in CHART_IDS:
            raise ValueError(f"unknown chart id {chart_id}")
        self.charts.setdefault(chart_id, {}).update(data)

    def grade(self, estimate: float, interval, levels, samples: int, **kwargs):
        return grade(estimate, interval, levels, samples=samples, min_samples=self.min_samples,
                     **kwargs)


def _normal_quantile(p: float) -> float:
    """Inverse standard normal CDF (Acklam's rational approximation, |error| < 1.2e-9)."""
    a = (-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02,
         1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00)
    b = (-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02,
         6.680131188771972e+01, -1.328068155288572e+01)
    c = (-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00,
         -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00)
    d = (7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00,
         3.754408661907416e+00)
    if p < 0.02425:
        q = math.sqrt(-2*math.log(p))
        return (((((c[0]*q+c[1])*q+c[2])*q+c[3])*q+c[4])*q+c[5]) / ((((d[0]*q+d[1])*q+d[2])*q+d[3])*q+1)
    if p > 1 - 0.02425:
        return -_normal_quantile(1 - p)
    q = p - 0.5
    r = q*q
    return (((((a[0]*r+a[1])*r+a[2])*r+a[3])*r+a[4])*r+a[5])*q / (((((b[0]*r+b[1])*r+b[2])*r+b[3])*r+b[4])*r+1)


def wilson(successes: int, n: int, z: float) -> tuple[float, float]:
    """Wilson score interval of a proportion."""
    if n <= 0:
        return (0.0, 1.0)
    p = successes / n
    denominator = 1 + z*z/n
    centre = (p + z*z/(2*n)) / denominator
    half = z*math.sqrt(p*(1 - p)/n + z*z/(4*n*n)) / denominator
    return (max(0.0, centre - half), min(1.0, centre + half))


def r(value: Any, digits: int = 4) -> Any:
    """Round floats for evidence (NaN stays NaN, written as null)."""
    if isinstance(value, (list, tuple)):
        return [r(v, digits) for v in value]
    try:
        f = float(value)
    except (TypeError, ValueError):
        return value
    if not math.isfinite(f):
        return None
    return float(f"{f:.{digits}g}")


def time_window(times: Any, pad_s: float = 0.0) -> list[float] | None:
    """[first, last] simulation time (s) of an event, for evidence `time_window_s`
    (the report zooms its charts there), or None without finite times."""
    t = np.asarray(times, float)
    t = t[np.isfinite(t)]
    if t.size == 0:
        return None
    return [round(float(t.min()) - pad_s, 3), round(float(t.max()) + pad_s, 3)]


def step_rows(run: Any) -> np.ndarray:
    """Truth/capture step of every steps.csv row (the row's simulation time / step)."""
    return np.rint(run.steps["sim_time_s"] / run.step_s).astype(int)


def step_truth(ctx: Context) -> dict[str, np.ndarray] | None:
    """True bearing error of the tracked target on every tracking step (cached).

    The step's truth rows follow the frame timing rule (a frame captured at the
    step's time would show them), in the camera of the measurement the tower
    held, minus the operator's aim offset as the controller sees it
    (atan(offset / focal) with the measurement's claimed FOV). Radians.
    """
    if "step_truth" in ctx.shared:
        return ctx.shared["step_truth"]
    from ..truth import true_bearings
    run, assoc = ctx.run, ctx.association
    if assoc.tracked is None:
        ctx.shared["step_truth"] = None
        return None
    steps = run.steps
    rows = step_rows(run)
    camera = steps["measurement_camera_id"]
    tracking = (steps["mode"] == "TRACKER") & np.isfinite(camera)
    target = run.truth.targets[assoc.tracked]
    ax = np.full(steps.rows, np.nan)
    ay = ax.copy()
    rng = ax.copy()
    for camera_id in np.unique(camera[tracking]).astype(int):
        sel = tracking & (camera == camera_id)
        if camera_id not in ctx.mounts:
            continue
        tb = true_bearings(run.truth, ctx.mounts[camera_id], target, rows[sel])
        good = tb["valid"] & tb["in_front"]
        ax[sel] = np.where(good, tb["ax"], np.nan)
        ay[sel] = np.where(good, tb["ay"], np.nan)
        rng[sel] = np.where(good, tb["range_m"], np.nan)
    widths = np.array([run.camera_size(int(c))[0] if np.isfinite(c) else np.nan for c in camera])
    fov = steps["measurement_fov_rad"]
    focal = widths / (2*np.tan(fov/2))
    desired_x = np.arctan(np.nan_to_num(steps["offset_x_px"]) / focal)
    desired_y = np.arctan(np.nan_to_num(steps["offset_y_px"]) / focal)
    result = {"tracking": tracking, "rows": rows, "camera": camera, "focal": focal,
              "ax": ax, "ay": ay, "range_m": rng, "desired_x": desired_x, "desired_y": desired_y,
              "ex": ax - desired_x, "ey": ay - desired_y}
    result["valid"] = tracking & np.isfinite(result["ex"]) & np.isfinite(result["ey"])
    ctx.shared["step_truth"] = result
    return result


def held_measurements(ctx: Context) -> dict[str, np.ndarray]:
    """The reported bearing (rad) of the measurement the tower held on each step (cached)."""
    if "held" in ctx.shared:
        return ctx.shared["held"]
    m, steps = ctx.measurements, ctx.run.steps
    applied = m.outcome == "applied"
    by_seq = {int(s): i for i, s in enumerate(m.seq) if applied[i] and np.isfinite(s)}
    seq = steps["measurement_seq"]
    index = np.array([by_seq.get(int(s), -1) if np.isfinite(s) else -1 for s in seq])
    known = index >= 0
    if len(m) == 0:
        nan = np.full(index.size, np.nan)
        ax = ay = ffx = ffy = nan
        gyro = np.zeros(index.size, bool)
    else:
        safe = np.where(known, index, 0)
        ax = np.where(known, np.radians(m.ax_deg[safe]), np.nan)
        ay = np.where(known, np.radians(m.ay_deg[safe]), np.nan)
        ff_ok = known & (m.feedforward_valid[safe] == 1)
        # The feedforward the controller was given (rad/s; zero when not valid).
        ffx = np.where(ff_ok, np.radians(np.nan_to_num(m.ffx_deg_s[safe])), 0.0)
        ffy = np.where(ff_ok, np.radians(np.nan_to_num(m.ffy_deg_s[safe])), 0.0)
        gyro = known & (m.gyro_enabled[safe] == 1)
    ctx.shared["held"] = {"index": index, "known": known, "ax": ax, "ay": ay, "ffx": ffx, "ffy": ffy,
                          "gyro": gyro}
    return ctx.shared["held"]
