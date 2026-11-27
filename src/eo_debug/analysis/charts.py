"""Chart data for report.html, built from the analysis Context.

`chart_data(ctx, document)` returns one JSON-ready spec per id in CHART_IDS (in
page order). A spec says what to draw; the page's script turns it into ECharts
options. Kinds: "time" (shares the run's time axis; every time chart zooms
together), "xy" (scatter, spectrum, frequency response) and "bar" (histograms).
A spec with `unavailable` set draws a card with that reason instead.

Series reference a shared time base ("steps" or "measurements") instead of
repeating times, values keep 5 significant digits, NaN is a gap (null). A
series longer than POINT_CAP finite points is thinned with LTTB
(decimate.py) and then carries its own x values; `decimated` lists those charts.
"""
from __future__ import annotations

import math
from typing import Any, Callable

import numpy as np

from .checks import Context, step_truth
from .decimate import decimate
from .estimators import contiguous, first_order_response, welch
from .findings import CHART_IDS, CHARTS

#: Finite points per series above which a series is thinned for display
#: (10 000 is 80 s of 8 ms steps: a 60 s run is drawn at full resolution).
POINT_CAP = 10_000
SECTION = {c: section for section, ids in CHARTS.items() for c in ids}
MAX_MARKS = 200
MAX_SCATTER = 4000
DEG = 180/math.pi


def _num(v: float, digits: int = 5) -> float | None:
    if not math.isfinite(v):
        return None
    return float(f"{v:.{digits}g}")


def values(a: Any, digits: int = 5) -> list[float | None]:
    """JSON numbers with `digits` significant digits; non-finite becomes null."""
    arr = np.asarray(a, float).ravel()
    return [_num(float(v), digits) for v in arr]


def _merge_markers(markers: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """One marker per frequency (pan and tilt often share a crossover)."""
    out: list[dict[str, Any]] = []
    for m in markers:
        same = next((o for o in out if abs(o["at"] - m["at"]) <= 0.02*max(abs(m["at"]), 1e-9)), None)
        if same is None:
            out.append(dict(m))
        else:
            same["label"] += "; " + m["label"]
    return out


class _Builder:
    def __init__(self, ctx: Context, document: dict[str, Any], compare: Context | None = None):
        self.ctx = ctx
        self.other = compare
        self.doc = document
        self.run = ctx.run
        self.steps = ctx.run.steps
        self.m = ctx.measurements
        self.step_t = np.asarray(self.steps["sim_time_s"], float)
        self.meas_t = np.asarray(self.m.received_s, float) if len(self.m) else np.array([])
        self.decimated: set[str] = set()
        self.current = ""

    # ------------------------------------------------------------ helpers
    def series(self, name: str, y, *, base: str | None = None, x=None, slot: int = 1, dash: bool = False,
               kind: str = "line", step: bool = False, stack: str | None = None, ink: str | None = None,
               area: bool = False) -> dict[str, Any]:
        """One series on a time base (`base`) or with explicit `x`, thinned past POINT_CAP."""
        y = np.asarray(y, float)
        if base is not None:
            x_arr = self.step_t if base == "steps" else self.meas_t
        else:
            x_arr = np.asarray(x, float)
        spec: dict[str, Any] = {"name": name, "type": kind, "slot": slot, "dash": dash}
        if step:
            spec["step"] = True
        if stack:
            spec["stack"] = stack
        if ink:
            spec["ink"] = ink
        if area:
            spec["area"] = True
        finite = int(np.count_nonzero(np.isfinite(y) & np.isfinite(x_arr)))
        if kind == "scatter" and finite > MAX_SCATTER:
            keep = np.flatnonzero(np.isfinite(y) & np.isfinite(x_arr))
            keep = keep[np.linspace(0, keep.size - 1, MAX_SCATTER).astype(int)]
            spec["x"], spec["y"] = values(x_arr[keep], 7), values(y[keep])
            self.decimated.add(self.current)
        elif finite > POINT_CAP:
            if stack:     # stacked series must keep a common x: a plain stride
                stride = int(math.ceil(finite/POINT_CAP))
                xs, ys = x_arr[::stride], y[::stride]
            else:
                xs, ys, _ = decimate(x_arr, y, POINT_CAP)
            spec["x"], spec["y"] = values(xs, 7), values(ys)
            self.decimated.add(self.current)
        elif base is not None:
            spec["x"], spec["y"] = base, values(y)
        else:
            spec["x"], spec["y"] = values(x_arr, 7), values(y)
        return spec

    def bands(self, mask: np.ndarray, label: str) -> list[dict[str, Any]]:
        out = []
        for s in contiguous(np.asarray(mask, bool))[:MAX_MARKS]:
            out.append({"from": _num(self.step_t[s.start], 7), "to": _num(self.step_t[s.stop - 1], 7),
                        "label": label})
        return out

    def histogram(self, data: dict[str, np.ndarray], bins: int, lo: float | None = None,
                  hi: float | None = None) -> tuple[list[float | None], dict[str, list[int]]]:
        finite = {k: v[np.isfinite(v)] for k, v in data.items()}
        allv = np.concatenate([v for v in finite.values()]) if finite else np.array([])
        if allv.size == 0:
            return [], {}
        lo = float(np.percentile(allv, 0.5)) if lo is None else lo
        hi = float(np.percentile(allv, 99.5)) if hi is None else hi
        if hi <= lo:
            lo, hi = lo - 0.5, hi + 0.5
        edges = np.linspace(lo, hi, bins + 1)
        centres = (edges[:-1] + edges[1:])/2
        counts = {k: np.histogram(np.clip(v, lo, hi), edges)[0].astype(int).tolist() for k, v in finite.items()}
        return values(centres), counts

    # ------------------------------------------------------------ outcome
    def true_error_timeseries(self) -> dict[str, Any]:
        truth = step_truth(self.ctx)
        if truth is None:
            return {"unavailable": "no tracked target: the true error is unknown"}
        f = truth["focal"]
        return {"kind": "time", "title": "True error", "x": {"name": "time", "unit": "s"},
                "description": "The tracked target's true position relative to the aim point in the measuring "
                               "camera, on every TRACKER step. Shaded: TRACKER mode; lines: controller resets "
                               "and authority changes.",
                "panels": [{"y": {"name": "true error", "unit": "px"},
                            "series": [self.series("x", truth["ex"]*f, base="steps", slot=1),
                                       self.series("y", truth["ey"]*f, base="steps", slot=2, dash=True)]}],
                "areas": self.bands(self.steps["mode"] == "TRACKER", "TRACKER"),
                "lines": self.event_lines()}

    def event_lines(self) -> list[dict[str, Any]]:
        lines = []
        for i, text in enumerate(self.steps["reset_events"]):
            if text:
                lines.append({"at": _num(self.step_t[i], 7), "label": f"reset: {text}"})
        reason = self.steps["authority_reason"] if "authority_reason" in self.steps else None
        if reason is not None:
            for i in range(1, len(reason)):
                if reason[i] != reason[i - 1]:
                    lines.append({"at": _num(self.step_t[i], 7), "label": f"authority: {reason[i] or 'none'}",
                                  "muted": True})
        return sorted(lines, key=lambda d: d["at"] or 0)[:MAX_MARKS]

    def true_error_spectrum(self) -> dict[str, Any]:
        truth = step_truth(self.ctx)
        hook = self.ctx.charts.get("true_error_spectrum")
        if truth is None or not hook:
            return {"unavailable": "no tracking segment with truth"}
        segments = hook["segments"]
        s = hook.get("oscillation_segment") or max(segments, key=lambda s: s.stop - s.start)
        fs = 1/self.run.step_s
        segment = int(round(hook["window_s"]*fs))
        series = []
        freqs = None
        for axis, e, slot, dash in (("x", truth["ex"], 1, False), ("y", truth["ey"], 2, True)):
            px = (e*truth["focal"])[s]
            px = px[np.isfinite(px)]
            try:
                freqs, psd = welch(px, fs, min(segment, px.size))
            except ValueError:
                return {"unavailable": "the tracking segment is too short for a spectrum"}
            keep = (freqs > 0) & (freqs <= 20)
            series.append(self.series(axis, np.maximum(psd[keep], 1e-12), x=freqs[keep], slot=slot, dash=dash))
        markers = []
        osc = self.doc["metrics"].get("outcome", {}).get("oscillation")
        if osc and osc.get("frequency_hz"):
            markers.append({"at": osc["frequency_hz"], "label": f"observed {osc['frequency_hz']:.2f} Hz"
                            + ("" if osc.get("sustained") else " (decaying)")})
        loop = self.doc["metrics"].get("loop", {})
        for axis in ("pan", "tilt"):
            case = loop.get(axis, {}).get("measured", {})
            if case.get("crossover_hz"):
                markers.append({"at": case["crossover_hz"], "label": f"{axis} crossover {case['crossover_hz']:.2f} Hz",
                                "muted": True})
            if case.get("dominant_pole_hz"):
                markers.append({"at": case["dominant_pole_hz"],
                                "label": f"{axis} least-damped mode {case['dominant_pole_hz']:.2f} Hz", "muted": True})
        t0, t1 = self.step_t[s.start], self.step_t[s.stop - 1]
        return {"kind": "xy", "title": "True error spectrum",
                "description": f"Welch power spectrum of the true error over the tracking segment "
                               f"{t0:.1f}-{t1:.1f} s, with the observed oscillation and the loop model's predicted "
                               "crossover and least-damped mode.",
                "x": {"name": "frequency", "unit": "Hz", "type": "log", "min": 0.1, "max": 20},
                "panels": [{"y": {"name": "power", "unit": "px²/Hz", "type": "log"}, "series": series}],
                "vlines": _merge_markers(markers)}

    # ------------------------------------------------------------ comparison (--compare RUN_B)
    def _compare_inputs(self):
        if self.other is None:
            return None, "no comparison run (analyze_tracking.py RUN_A --compare RUN_B)"
        a, b = step_truth(self.ctx), step_truth(self.other)
        if a is None or b is None:
            return None, "a run has no tracked target: its true error is unknown"
        return (a, b), None

    def _labels(self) -> tuple[str, str]:
        comparison = self.doc.get("comparison") or {}
        kind = comparison.get("kind")
        b = comparison.get("b") or {}
        if kind == "controller":
            return (f"A ({(comparison.get('a') or {}).get('controller')})", f"B ({b.get('controller')})")
        return "A", "B (oracle)" if b.get("oracle") else "B"

    def compare_true_error(self) -> dict[str, Any]:
        inputs, reason = self._compare_inputs()
        if inputs is None:
            return {"unavailable": reason}
        (a, b), (label_a, label_b) = inputs, self._labels()
        b_t = np.asarray(self.other.run.steps["sim_time_s"], float)
        b_tracker = self.other.run.steps["mode"] == "TRACKER"
        panels = []
        for axis in ("x", "y"):
            ea = a["e" + axis] * a["focal"]
            eb = np.where(b_tracker, b["e" + axis] * b["focal"], np.nan)
            panels.append({"y": {"name": f"true error {axis}", "unit": "px"},
                           "series": [self.series(label_a, ea, base="steps", slot=1),
                                      self.series(label_b, eb, x=b_t, slot=3, dash=True)]})
        return {"kind": "time", "title": "True error: A and B",
                "description": "The true error of both runs on their own simulation time (same world, so the "
                               "target flies the same path), on TRACKER steps. Shaded: A in TRACKER.",
                "x": {"name": "time", "unit": "s"}, "panels": panels,
                "areas": self.bands(self.steps["mode"] == "TRACKER", "A TRACKER")}

    def compare_true_error_spectrum(self) -> dict[str, Any]:
        inputs, reason = self._compare_inputs()
        if inputs is None:
            return {"unavailable": reason}
        (a, b), (label_a, label_b) = inputs, self._labels()
        series, markers = [], []
        for ctx, truth, label, slot, dash in ((self.ctx, a, label_a, 1, False), (self.other, b, label_b, 3, True)):
            hook = ctx.charts.get("true_error_spectrum")
            if not hook or not hook.get("segments"):
                return {"unavailable": f"{label} has no tracking segment for a spectrum"}
            seg = hook.get("oscillation_segment") or max(hook["segments"], key=lambda s: s.stop - s.start)
            axis = hook.get("oscillation_axis") or "x"
            fs = 1/ctx.run.step_s
            px = (truth["e" + axis]*truth["focal"])[seg]
            px = px[np.isfinite(px)]
            try:
                freqs, psd = welch(px, fs, min(int(round(hook["window_s"]*fs)), px.size))
            except ValueError:
                return {"unavailable": f"{label}'s tracking segment is too short for a spectrum"}
            keep = (freqs > 0) & (freqs <= 20)
            series.append(self.series(f"{label} ({axis})", np.maximum(psd[keep], 1e-12), x=freqs[keep], slot=slot,
                                      dash=dash))
            osc = ctx.shared.get("oscillation")
            if osc:
                markers.append({"at": osc["frequency_hz"], "label": f"{label} oscillation {osc['frequency_hz']:.2f} Hz"})
        return {"kind": "xy", "title": "True error spectrum: A and B",
                "description": "Welch spectrum of each run's true error over its oscillating segment (else its "
                               "longest tracking segment), on the axis that oscillates most.",
                "x": {"name": "frequency", "unit": "Hz", "type": "log", "min": 0.1, "max": 20},
                "panels": [{"y": {"name": "power", "unit": "px²/Hz", "type": "log"}, "series": series}],
                "vlines": _merge_markers(markers)}

    # ------------------------------------------------------------ tracker
    def _tracked(self):
        assoc = self.ctx.association
        b = assoc.tracked_bearings()
        return assoc, b

    def bearing_timeseries(self) -> dict[str, Any]:
        assoc, b = self._tracked()
        if b is None or len(self.m) == 0:
            return {"unavailable": "no tracked target"}
        panels = []
        for axis, rep, true in (("x", self.m.ax_deg, b.ax), ("y", self.m.ay_deg, b.ay)):
            usable = self.m.usable.astype(bool)
            panels.append({"y": {"name": f"{axis} bearing", "unit": "deg"},
                           "series": [self.series(f"true {axis}", np.where(b.ok, np.degrees(true), np.nan),
                                                  base="measurements", slot=1),
                                      self.series(f"reported {axis}", np.where(usable, rep, np.nan),
                                                  base="measurements", slot=2, dash=True)]})
        return {"kind": "time", "title": "Reported vs true bearing", "x": {"name": "time", "unit": "s"},
                "description": f"Each tracker measurement's reported bearing against {assoc.tracked}'s true bearing "
                               "at the frame's capture time (camera axes).",
                "panels": panels}

    def tracker_geometry(self, axis: str) -> dict[str, Any]:
        hook = self.ctx.charts.get(f"tracker_geometry_{axis}")
        if not hook:
            reason = next((s["reason"] for s in self.doc["skipped_checks"] if s["check"].startswith("tracker geometry")),
                          "no geometry fit")
            return {"unavailable": reason}
        f = hook["focal_px"]
        true_px, rep_px = hook["true_tan"]*f, hook["reported_tan"]*f
        k, c = hook["k"], hook["c"]
        finite = np.isfinite(true_px)
        lo, hi = float(np.nanmin(true_px[finite])), float(np.nanmax(true_px[finite]))
        pad = max(1.0, 0.05*(hi - lo))
        line_x = np.array([lo - pad, hi + pad])
        note = f"fit: reported = {k:.4f} x true {c*f:+.1f} px"
        if not hook["scale_determined"]:
            note += " (scale not measurable here: the true bearing moved less than the target's size, so k is fixed at 1)"
        elif axis == "x" and hook.get("fov_used_deg") is not None:
            note += f"; implied FOV {hook['fov_used_deg']:.2f} deg (camera {hook['actual_fov_deg']:.2f} deg)"
        return {"kind": "xy", "title": f"Tracker geometry ({axis})",
                "description": f"tan(reported) against tan(true) bearing on camera {hook['camera_id']}, in pixels "
                               "from the image centre. A healthy tracker sits on the identity line; the fit's slope is "
                               "the bearing scale (wrong FOV), its offset the bias.",
                "x": {"name": f"true {axis}", "unit": "px"},
                "panels": [{"y": {"name": f"reported {axis}", "unit": "px"},
                            "series": [self.series("measurements", rep_px, x=true_px, kind="scatter", slot=1),
                                       self.series("fit", k*line_x + c*f, x=line_x, slot=2),
                                       self.series("identity (ideal)", line_x, x=line_x, ink="muted", dash=True)]}],
                "note": note}

    def tracker_residuals(self) -> dict[str, Any]:
        data = {}
        for axis in ("x", "y"):
            hook = self.ctx.charts.get(f"tracker_geometry_{axis}")
            if hook:
                data[axis] = (hook["reported_tan"] - (hook["k"]*hook["true_tan"] + hook["c"]))*hook["focal_px"]
        if not data:
            return {"unavailable": "no geometry fit"}
        centres, counts = self.histogram(data, 60)
        return {"kind": "bar", "title": "Tracker residuals",
                "description": "Reported minus fitted position (px): the tracker's noise around its own geometry fit. "
                               "A wide or two-humped shape means jitter or jumps between points on the target.",
                "x": {"name": "residual", "unit": "px"},
                "panels": [{"y": {"name": "measurements", "unit": "count"},
                            "series": [{"name": a, "type": "bar", "slot": i + 1, "x": centres, "y": counts[a]}
                                       for i, a in enumerate(counts)]}]}

    def latency_histogram(self) -> dict[str, Any]:
        use = self.m.usable.astype(bool) if len(self.m) else np.array([], bool)
        if np.count_nonzero(use) < 3:
            return {"unavailable": "fewer than 3 usable measurements"}
        ms = (self.m.received_s[use] - self.m.frame_capture_ns[use]/1e9)*1e3
        step_ms = self.run.step_s*1e3
        lo = math.floor(np.nanmin(ms)/step_ms)*step_ms - step_ms/2
        hi = math.ceil(np.nanmax(ms)/step_ms)*step_ms + step_ms/2
        bins = int(round((hi - lo)/step_ms))
        if bins > 80:
            centres, counts = self.histogram({"latency": ms}, 60)
        else:
            centres, counts = self.histogram({"latency": ms}, max(bins, 1), lo, hi)
        lat = self.doc["metrics"].get("latency_s", {})
        warn = self.ctx.config["tracker"]["latency_p95_s"]["warning"]*1e3
        markers = [{"at": _num(lat["p95"]*1e3), "label": f"p95 {lat['p95']*1e3:.0f} ms"}] if lat.get("p95") else []
        markers.append({"at": warn, "label": f"warning {warn:.0f} ms", "muted": True})
        return {"kind": "bar", "title": "Measurement latency",
                "description": "Tower receive time minus the frame's capture time, per usable measurement.",
                "x": {"name": "latency", "unit": "ms"},
                "panels": [{"y": {"name": "measurements", "unit": "count"},
                            "series": [{"name": "latency", "type": "bar", "slot": 1, "x": centres,
                                        "y": counts["latency"]}]}],
                "vlines": markers}

    def capture_time_errors(self) -> dict[str, Any]:
        if len(self.m) == 0:
            return {"unavailable": "no tracker measurements"}
        valid = (self.m.tracking_valid == 1) & self.m.frame_known
        diff = np.where(valid, (self.m.claimed_capture_ns - self.m.frame_capture_ns)/1e6, np.nan)
        th = self.doc["metrics"].get("timing_honesty", {})
        return {"kind": "time", "title": "Claimed capture time error", "x": {"name": "time", "unit": "s"},
                "description": "Each measurement's claimed capture time minus its frame's real capture time. "
                               "An honest tracker is exactly 0.",
                "panels": [{"y": {"name": "claimed − frame capture", "unit": "ms"},
                            "series": [self.series("capture time error", diff, base="measurements", kind="scatter")]}],
                "note": f"{th.get('capture_mismatch', 0)} mismatched, {th.get('unknown_frame', 0)} with an unknown "
                        f"frame, of {th.get('valid', 0)} valid measurements"}

    def fov_timeline(self) -> dict[str, Any]:
        if len(self.m) == 0:
            return {"unavailable": "no tracker measurements"}
        return {"kind": "time", "title": "FOV: claimed vs frame", "x": {"name": "time", "unit": "s"},
                "description": "The FOV each measurement claims, the FOV its frame was rendered with and the FOV the "
                               "frame's metadata gave. They differ only during a zoom.",
                "panels": [{"y": {"name": "horizontal FOV", "unit": "deg"},
                            "series": [self.series("frame (actual)", np.degrees(self.m.actual_fov_rad),
                                                   base="measurements", slot=1, step=True),
                                       self.series("metadata", np.degrees(self.m.metadata_fov_rad),
                                                   base="measurements", slot=3, dash=True, step=True),
                                       self.series("claimed", np.degrees(self.m.claimed_fov_rad),
                                                   base="measurements", slot=2, kind="scatter")]}]}

    def association_timeline(self) -> dict[str, Any]:
        assoc = self.ctx.association
        if len(self.m) == 0 or not assoc.candidates:
            return {"unavailable": "no truth targets or no measurements to associate"}
        names = list(assoc.candidates)
        a = assoc.assigned
        idx = np.where(a >= 0, a, np.nan).astype(float)
        none = np.where(a == -1, len(names), np.nan).astype(float)
        categories = names + ["none (no target near)"]
        return {"kind": "time", "title": "Association", "x": {"name": "time", "unit": "s"},
                "description": "The truth target each usable measurement was associated with, or none when it was "
                               "outside every target's gate.",
                "panels": [{"y": {"name": "target", "unit": "", "type": "category", "categories": categories},
                            "series": [self.series("assigned target", idx, base="measurements", kind="scatter", slot=1),
                                       self.series("no target near", none, base="measurements", kind="scatter",
                                                   slot=8)]}],
                "lines": [{"at": _num(s["received_s"], 7), "label": f"switch {s['from']} → {s['to']}"}
                          for s in assoc.switches[:MAX_MARKS]]}

    def feedforward_vs_true(self) -> dict[str, Any]:
        ff = self.ctx.shared.get("ff_truth")
        if ff is None:
            reason = next((s["reason"] for s in self.doc["skipped_checks"] if "feedforward" in s["check"]),
                          "no valid feedforward samples")
            return {"unavailable": reason}
        mask = ff["mask"]
        panels = []
        for axis, true, rep in (("x", ff["true_x"], self.m.ffx_deg_s), ("y", ff["true_y"], self.m.ffy_deg_s)):
            panels.append({"y": {"name": f"{axis} rate", "unit": "deg/s"},
                           "series": [self.series(f"true line-of-sight {axis}", np.where(mask, true, np.nan),
                                                  base="measurements", slot=1),
                                      self.series(f"reported feedforward {axis}", np.where(mask, rep, np.nan),
                                                  base="measurements", slot=2, dash=True)]})
        return {"kind": "time", "title": "Feedforward vs true rate", "x": {"name": "time", "unit": "s"},
                "description": "The tracker's reported target rate against the true line-of-sight rate (camera "
                               "rotation removed).", "panels": panels}

    def refusals_timeline(self) -> dict[str, Any]:
        p = self.run.packets
        tracker = np.isin(p["kind"], ("measurement", "fov"))
        refused = tracker & (p["outcome"] == "refused")
        times = list(p["received_s"][refused])
        reasons = [f"refused: {x}" for x in p["reason"][refused]]
        for t, why in self.run.rejected_datagram_times:
            times.append(t)
            reasons.append(f"undecodable: {why}")
        if not times:
            return {"unavailable": "no refused packets or undecodable datagrams"}
        categories = sorted(set(reasons))
        y = np.array([categories.index(r) for r in reasons], float)
        order = np.argsort(times)
        return {"kind": "time", "title": "Refusals", "x": {"name": "time", "unit": "s"},
                "description": "Tracker packets the tower refused and datagrams it could not decode, by reason.",
                "panels": [{"y": {"name": "reason", "unit": "", "type": "category", "categories": categories},
                            "series": [self.series("refusal", y[order], x=np.asarray(times)[order], kind="scatter",
                                                   slot=8)]}]}

    # ------------------------------------------------------------ simulator
    def gyro_vs_truth(self) -> dict[str, Any]:
        hook = self.ctx.charts.get("gyro_vs_truth")
        if not hook:
            return {"unavailable": "no sensor-head truth or no gyro columns"}
        use = hook["use"]
        panels = []
        for i, axis in enumerate("xyz"):
            panels.append({"y": {"name": f"rate about {axis}", "unit": "rad/s"},
                           "series": [self.series(f"truth {axis}", np.where(use, hook["true"][:, i], np.nan),
                                                  base="steps", slot=1),
                                      self.series(f"gyro {axis}", np.where(use, hook["measured"][:, i], np.nan),
                                                  base="steps", slot=2, dash=True)]})
        return {"kind": "time", "title": "Payload gyro vs truth", "x": {"name": "time", "unit": "s"},
                "description": f"The payload gyro against the sensor head's true angular velocity (IMU axes), truth "
                               f"shifted by the best lag ({hook['lag_steps']} step(s)).", "panels": panels}

    def encoder_vs_truth(self) -> dict[str, Any]:
        hook = self.ctx.charts.get("encoder_vs_truth")
        if not hook:
            return {"unavailable": "no vehicle or sensor-head truth"}
        full = np.full(self.steps.rows, np.nan)
        full[hook["use"]] = hook["error_mrad"]
        return {"kind": "time", "title": "Encoders vs truth", "x": {"name": "time", "unit": "s"},
                "description": "Angle between the attitude the joint encoders imply and the sensor head's true "
                               "attitude.",
                "panels": [{"y": {"name": "attitude error", "unit": "mrad"},
                            "series": [self.series("encoder error", full, base="steps", slot=1)]}]}

    # ------------------------------------------------------------ controller
    def controller_output(self) -> dict[str, Any]:
        truth = step_truth(self.ctx)
        panels = []
        if truth is not None:
            panels.append({"y": {"name": "true error", "unit": "deg"},
                           "series": [self.series("x", truth["ex"]*DEG, base="steps", slot=1),
                                      self.series("y", truth["ey"]*DEG, base="steps", slot=2, dash=True)]})
        panels.append({"y": {"name": "controller output", "unit": "deg/s"},
                       "series": [self.series("pan rate", self.steps["controller_pan_rate_rad_s"]*DEG, base="steps",
                                              slot=1),
                                  self.series("tilt rate", self.steps["controller_tilt_rate_rad_s"]*DEG,
                                              base="steps", slot=2, dash=True)]})
        return {"kind": "time", "title": "Controller output vs true error", "x": {"name": "time", "unit": "s"},
                "description": "What the track controller demanded (before the safety layer) against the true "
                               "error it should remove. Pan corrects x, tilt corrects y.", "panels": panels}

    def controller_terms(self) -> dict[str, Any]:
        fields = set(self.run.diagnostic_fields)
        steps = self.steps
        areas = []
        if "saturated" in fields and "ctl_saturated" in steps:
            areas = self.bands(np.nan_to_num(steps["ctl_saturated"]) > 0.5, "saturated")
        terms = [t for t in ("p", "i", "d", "ff", "vehicle") if f"{t}_pan" in fields and f"{t}_tilt" in fields]
        if {"p", "i", "d"} <= set(terms):
            names = {"p": "proportional", "i": "integral", "d": "derivative", "ff": "feedforward",
                     "vehicle": "vehicle rotation"}
            panels = []
            for axis in ("pan", "tilt"):
                series = [self.series(names[t], steps[f"ctl_{t}_{axis}"]*DEG, base="steps", slot=n + 1,
                                      stack=f"terms_{axis}", area=True)
                          for n, t in enumerate(terms)]
                if f"final_{axis}" in fields:
                    series.append(self.series("final output", steps[f"ctl_final_{axis}"]*DEG, base="steps",
                                              ink="primary"))
                panels.append({"y": {"name": f"{axis} terms", "unit": "deg/s"}, "series": series})
            return {"kind": "time", "title": "Controller terms", "x": {"name": "time", "unit": "s"},
                    "description": "The PID's terms per axis, stacked (their sum is the raw demand); the final output "
                                   "after shaping as a line. Shaded: a downstream limit changed the demand.",
                    "panels": panels, "areas": areas}
        numeric = [f for f in self.run.diagnostic_fields if f"ctl_{f}" in steps
                   and np.issubdtype(np.asarray(steps[f"ctl_{f}"]).dtype, np.number)][:8]
        if not numeric:
            return {"unavailable": "the controller records no diagnostics (optional diagnostics() hook)"}
        return {"kind": "time", "title": "Controller diagnostics", "x": {"name": "time", "unit": "s"},
                "description": "The controller's own diagnostics, as recorded (units as the controller defines them).",
                "panels": [{"y": {"name": "value", "unit": ""},
                            "series": [self.series(f, steps[f"ctl_{f}"], base="steps", slot=n + 1)
                                       for n, f in enumerate(numeric)]}],
                "areas": areas}

    def compensation_error(self) -> dict[str, Any]:
        hook = self.ctx.charts.get("compensation_error")
        if not hook:
            reason = next((s["reason"] for s in self.doc["skipped_checks"]
                           if s["check"] == "controller.compensation_error"), "not measured")
            return {"unavailable": reason}
        x = np.full(self.steps.rows, np.nan)
        y = x.copy()
        x[hook["step"]], y[hook["step"]] = hook["error_px"][:, 0], hook["error_px"][:, 1]
        return {"kind": "time", "title": "Latency compensation error", "x": {"name": "time", "unit": "s"},
                "description": "The controller's age-compensated error minus what a perfect propagation of the "
                               "tracker's measurement to now would give (from truth, the tracker's fitted geometry "
                               "and its own feedforward error). Includes the tracker's noise.",
                "panels": [{"y": {"name": "compensation error", "unit": "px"},
                            "series": [self.series("x", x, base="steps", slot=1),
                                       self.series("y", y, base="steps", slot=2, dash=True)]}]}

    def controller_direction(self) -> dict[str, Any]:
        hook = self.ctx.charts.get("controller_direction")
        if not hook:
            reason = next((s["reason"] for s in self.doc["skipped_checks"]
                           if s["check"] == "controller.wrong_direction"), "not measured")
            return {"unavailable": reason}
        series, notes = [], []
        for axis, slot in (("x", 1), ("y", 2)):
            if f"{axis}_slope" not in hook:
                continue
            dx, du = hook[f"{axis}_error_change"]*DEG, hook[f"{axis}_rate_change"]*DEG
            slope = hook[f"{axis}_slope"]
            series.append(self.series(f"{axis} new measurements", du, x=dx, kind="scatter", slot=slot))
            span = float(np.nanpercentile(np.abs(dx), 99)) if dx.size else 1.0
            line = np.array([-span, span])
            series.append(self.series(f"{axis} fit ({slope:+.2f}/s)", slope*line, x=line, slot=slot, dash=True))
            notes.append(f"{axis}: {slope:+.2f}/s")
        return {"kind": "xy", "title": "Controller direction",
                "description": "At each new measurement: the change of the demanded bearing rate against the change of "
                               "the error. A stabilising controller slopes down (negative); up means it pushes the "
                               "wrong way.",
                "x": {"name": "error change", "unit": "deg"},
                "panels": [{"y": {"name": "demanded rate change", "unit": "deg/s"}, "series": series}],
                "note": "fitted slopes " + ", ".join(notes)}

    def controller_call_time(self) -> dict[str, Any]:
        calls = self.steps["controller_call_ns"]
        calls = calls[np.isfinite(calls)]/1e3
        if calls.size < 3:
            return {"unavailable": "too few timed controller calls"}
        hi = float(np.percentile(calls, 99.5))
        centres, counts = self.histogram({"calls": calls}, 60, float(calls.min()), hi)
        p99 = float(np.percentile(calls, 99))
        step_us = self.run.step_s*1e6
        warn = self.ctx.config["controller"]["call_p99_step_fraction"]["warning"]*step_us
        return {"kind": "bar", "title": "Controller call time",
                "description": f"Wall time of each controller update on the simulation thread (the step is "
                               f"{step_us:.0f} µs; the warning level is {warn:.0f} µs at the 99th percentile). The "
                               "last bin holds everything above the 99.5th percentile.",
                "x": {"name": "call time", "unit": "µs"},
                "panels": [{"y": {"name": "calls", "unit": "count"},
                            "series": [{"name": "calls", "type": "bar", "slot": 1, "x": centres,
                                        "y": counts["calls"]}]}],
                "vlines": [{"at": _num(p99), "label": f"p99 {p99:.0f} µs"}],
                "note": f"max {calls.max():.0f} µs"}

    def controller_events(self) -> dict[str, Any]:
        text = self.steps["reset_events"]
        times, reasons = [], []
        for i, t in enumerate(text):
            if t:
                for reason in str(t).split("|"):
                    times.append(self.step_t[i])
                    reasons.append(reason)
        errors = self.doc["metrics"].get("controller", {}).get("errors")
        note = None
        if errors:
            note = (f"{errors.get('controller_errors', 0)} controller exception(s), "
                    f"{errors.get('controller_output_refused', 0)} refused output(s) "
                    "(counts only; their times are not recorded)")
        if not times:
            return {"unavailable": "no controller resets" + (f"; {note}" if note else "")}
        categories = sorted(set(reasons))
        return {"kind": "time", "title": "Controller resets", "x": {"name": "time", "unit": "s"},
                "description": "Each time the tower reset the controller, by reason. Shaded: TRACKER mode.",
                "panels": [{"y": {"name": "reason", "unit": "", "type": "category", "categories": categories},
                            "series": [self.series("reset", np.array([categories.index(r) for r in reasons], float),
                                                   x=np.asarray(times), kind="scatter", slot=1)]}],
                "areas": self.bands(self.steps["mode"] == "TRACKER", "TRACKER"), "note": note}

    # ------------------------------------------------------------ motors
    def motor_response(self) -> dict[str, Any]:
        fits = self.ctx.shared.get("motor_fits", {})
        dt = self.run.step_s
        panels, notes = [], []
        for axis in ("pan", "tilt"):
            u = self.steps[f"commanded_{axis}_rate_rad_s"]
            y = self.steps[f"measured_{axis}_rate_rad_s"]
            series = [self.series("commanded", u*DEG, base="steps", slot=1),
                      self.series("measured", y*DEG, base="steps", slot=2, dash=True)]
            fit = fits.get(axis)
            if fit is not None:
                f = fit["fit"]
                model = f.gain*first_order_response(np.nan_to_num(u), dt, int(round(f.delay_s/dt)), f.tau_s)
                model = np.where(np.isfinite(u), model, np.nan)
                series.append(self.series("fitted model", model*DEG, base="steps", slot=3))
                notes.append(f"{axis}: gain {f.gain:.3f}, delay {f.delay_s*1e3:.0f} ms, "
                             f"time constant {f.tau_s*1e3:.0f} ms")
            else:
                notes.append(f"{axis}: not identified")
            panels.append({"y": {"name": f"{axis} rate", "unit": "deg/s"}, "series": series})
        return {"kind": "time", "title": "Motor response", "x": {"name": "time", "unit": "s"},
                "description": "Commanded rate (after the safety layer) against the measured joint rate, with the "
                               "identified delay + first-order model.", "panels": panels, "note": "; ".join(notes)}

    # ------------------------------------------------------------ loop
    def loop_bode(self) -> dict[str, Any]:
        hook = self.ctx.charts.get("loop_bode")
        if not hook:
            reason = next((s["reason"] for s in self.doc["skipped_checks"] if s["check"] == "loop"),
                          "no loop model")
            return {"unavailable": reason}
        mag, phase, markers = [], [], []
        loop = self.doc["metrics"].get("loop", {})
        for axis, slot in (("pan", 1), ("tilt", 2)):
            for tracker, dash in (("ideal", False), ("measured", True)):
                curve = hook.get(f"{axis}_{tracker}")
                if not curve:
                    continue
                f = curve["frequency_hz"]
                keep = np.unique(np.linspace(0, f.size - 1, min(f.size, 600)).astype(int))
                label = f"{axis}, {tracker} tracker"
                mag.append(self.series(label, curve["magnitude_db"][keep], x=f[keep], slot=slot, dash=dash))
                phase.append(self.series(label, curve["phase_deg"][keep], x=f[keep], slot=slot, dash=dash))
            case = loop.get(axis, {}).get("measured", {})
            if case.get("crossover_hz"):
                markers.append({"at": case["crossover_hz"], "label": f"{axis} crossover {case['crossover_hz']:.2f} Hz "
                                f"(PM {case['phase_margin_deg']:.0f}°)" if case.get("phase_margin_deg") is not None
                                else f"{axis} crossover {case['crossover_hz']:.2f} Hz"})
        return {"kind": "xy", "title": "Loop frequency response",
                "description": "Open-loop response of the loop model (controller, identified motor and measurement "
                               "delay) with an ideal tracker and with the tracker's measured bearing scale. Phase "
                               "margin is the phase above −180° where the magnitude crosses 0 dB.",
                "x": {"name": "frequency", "unit": "Hz", "type": "log", "min": 0.01, "max": 1/(2*self.run.step_s)},
                "panels": [{"y": {"name": "magnitude", "unit": "dB"}, "series": mag, "hlines": [{"at": 0, "label": "0 dB"}]},
                           {"y": {"name": "phase", "unit": "deg"}, "series": phase,
                            "hlines": [{"at": -180, "label": "−180°"}]}],
                "vlines": _merge_markers(markers)}


def chart_data(ctx: Context, document: dict[str, Any], compare: Context | None = None) -> dict[str, Any]:
    """{"time_bases", "charts" (one spec per CHART_IDS entry), "decimated", "point_cap"}.
    `compare`: run B's analysis context for the comparison charts."""
    b = _Builder(ctx, document, compare)
    builders: dict[str, Callable[[], dict[str, Any]]] = {
        "tracker_geometry_x": lambda: b.tracker_geometry("x"),
        "tracker_geometry_y": lambda: b.tracker_geometry("y"),
    }
    charts = {}
    for chart_id in CHART_IDS:
        b.current = chart_id
        build = builders.get(chart_id) or getattr(b, chart_id)
        try:
            spec = build()
        except Exception as error:      # one chart's failure must not cost the report
            spec = {"unavailable": f"chart could not be drawn: {type(error).__name__}: {error}"}
        spec.setdefault("title", chart_id.replace("_", " ").capitalize())
        spec.update(id=chart_id, section=SECTION[chart_id])
        charts[chart_id] = spec
    return {"time_bases": {"steps": values(b.step_t, 7), "measurements": values(b.meas_t, 7)},
            "charts": charts, "decimated": sorted(b.decimated), "point_cap": POINT_CAP,
            "duration_s": _num(float(b.step_t[-1]), 7) if b.step_t.size else 0}
