#!/usr/bin/env python3
"""Summarise finished runs for before/after comparison, and compare their traces.

Per run (a `scripts/run_example.py --output` directory):

- wall-pacing lateness per camera-cycle position (`step_index % 5`, position 0 is
  the step on which every camera renders), p50 and p99, first 25 steps skipped
  (docs/reference/tracking-debug.md, "Lateness by camera-cycle position");
- catch-up length: consecutive steps from each render step whose lateness is at
  least 0.1 ms, mean and p99;
- controller work time per step, p50 and p99;
- emitter health and per-stream frame counts from operator/network_summary.txt.

`--traces A B` also compares two runs' recorded traces (tracking_debug/steps.csv
joint angles and rates of every tower, ground_truth.csv poses) row by row and
reports whether they are bit-identical, or the largest difference. The first
tower's steps are `steps`; another tower's (operator/<tower>/tracking_debug/)
are `steps_<tower>`, "missing" when only one run recorded it.

Usage:
  python tools/validation/score_run_baseline.py outputs/RUN [outputs/RUN ...] [--json FILE]
  python tools/validation/score_run_baseline.py --traces outputs/RUN_A outputs/RUN_B
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from pathlib import Path
from typing import Any, Sequence

SKIP_STEPS = 25
CAUGHT_UP_MS = 0.1
POSITIONS = 5
TRACE_COLUMNS = ("pan_rad", "tilt_rad", "joint_pan_rate_rad_s", "joint_tilt_rate_rad_s",
                 "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s")


def percentile(values: Sequence[float], q: float) -> float | None:
    """Linear-interpolated percentile (numpy's default method)."""
    if not values:
        return None
    ordered = sorted(values)
    rank = (len(ordered) - 1) * q / 100.0
    low = math.floor(rank)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)


def _rounded(value: float | None, digits: int = 3) -> float | None:
    return None if value is None else round(value, digits)


def pacing(run: Path) -> dict[str, Any]:
    rows = [(int(row["step_index"]), float(row["lateness_ms"]))
            for row in csv.DictReader((run / "pacing.csv").open(encoding="utf-8", newline=""))]
    rows = [row for row in rows if row[0] > SKIP_STEPS]
    by_position: list[list[float]] = [[] for _ in range(POSITIONS)]
    for step, lateness in rows:
        by_position[step % POSITIONS].append(lateness)
    catch_up: list[int] = []
    lateness_by_step = dict(rows)
    for step, _ in rows:
        if step % POSITIONS:
            continue
        length = 0
        while lateness_by_step.get(step + length, 0.0) >= CAUGHT_UP_MS:
            length += 1
        catch_up.append(length)
    return {
        "steps": len(rows),
        "lateness_p50_ms": [_rounded(percentile(values, 50)) for values in by_position],
        "lateness_p99_ms": [_rounded(percentile(values, 99)) for values in by_position],
        "catch_up_mean": _rounded(sum(catch_up) / len(catch_up) if catch_up else None, 2),
        "catch_up_p99": _rounded(percentile(catch_up, 99), 1),
    }


def controller_work(run: Path) -> dict[str, Any]:
    path = run / "operator/controller_steps.csv"
    if not path.exists():
        return {}
    work = [float(row["controller_work_ms"]) for row in csv.DictReader(path.open(encoding="utf-8", newline=""))
            if row.get("controller_work_ms")]
    return {"controller_work_p50_ms": _rounded(percentile(work, 50)),
            "controller_work_p99_ms": _rounded(percentile(work, 99))}


def network_summary(run: Path) -> dict[str, Any]:
    path = run / "operator/network_summary.txt"
    if not path.exists():
        return {}
    text = path.read_text(encoding="utf-8")
    out: dict[str, Any] = {}
    for key in ("paced_emitter_invalidated", "paced_emitter_interruption_recoveries",
                "paced_emitter_dropped_batches", "commands_refused_by_safety_layer"):
        match = re.search(rf"^{key}: (\S+)", text, re.M)
        if match:
            out[key] = match.group(1)
    emitter = re.search(r"^emitter: (.*)$", text, re.M)
    if emitter:
        fields = dict(item.split("=", 1) for item in emitter.group(1).split())
        out["emitter_dropped"] = fields.get("dropped")
        out["emitter_starved"] = fields.get("starved")
    streams = {}
    for name, frames, errors in re.findall(r"^  (\S+): frames=(\d+) .*?errors=(\d+)", text, re.M):
        streams[name] = {"frames": int(frames), "errors": int(errors)}
    out["video_streams"] = streams
    return out


def summarise(run: Path) -> dict[str, Any]:
    identity = json.loads((run / "run.json").read_text(encoding="utf-8"))
    return {"run": run.name, "example": identity.get("example"),
            "duration_s": identity.get("duration_s"),
            **pacing(run), **controller_work(run), **network_summary(run)}


def _columns(path: Path, wanted: Sequence[str] | None) -> tuple[list[str], list[list[str]]]:
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.reader(handle)
        header = next(reader)
        keep = [i for i, name in enumerate(header) if wanted is None or name in wanted]
        if wanted is None:
            keep = [i for i, name in enumerate(header) if name not in ("wall_time_s",)]
        return [header[i] for i in keep], [[row[i] for i in keep] for row in reader]


def _trace_files(run: Path) -> list[tuple[str, str]]:
    """(label, path relative to the run) of every tower's recorded steps."""
    files = [("steps", "operator/tracking_debug/steps.csv")]
    for path in sorted((run / "operator").glob("*/tracking_debug/steps.csv")):
        files.append((f"steps_{path.parent.parent.name}", path.relative_to(run).as_posix()))
    return files


def compare_traces(a: Path, b: Path) -> dict[str, Any]:
    out = {}
    towers = dict(_trace_files(a))
    towers.update(_trace_files(b))
    for label, relative, wanted in (*((label, relative, TRACE_COLUMNS) for label, relative in towers.items()),
                                    ("ground_truth", "ground_truth.csv", None)):
        pa, pb = a / relative, b / relative
        if not (pa.exists() and pb.exists()):
            out[label] = "missing"
            continue
        names, rows_a = _columns(pa, wanted)
        names_b, rows_b = _columns(pb, wanted)
        if names != names_b:
            out[label] = "different columns"
            continue
        count = min(len(rows_a), len(rows_b))
        identical = differing = 0
        largest = 0.0
        for row_a, row_b in zip(rows_a[:count], rows_b[:count]):
            if row_a == row_b:
                identical += 1
                continue
            differing += 1
            for x, y in zip(row_a, row_b):
                try:
                    largest = max(largest, abs(float(x) - float(y)))
                except ValueError:
                    pass
        out[label] = {"rows_compared": count, "rows_a": len(rows_a), "rows_b": len(rows_b),
                      "identical_rows": identical, "differing_rows": differing,
                      "max_abs_difference": largest, "columns": len(names)}
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="*", type=Path)
    parser.add_argument("--traces", nargs=2, type=Path, metavar=("RUN_A", "RUN_B"))
    parser.add_argument("--json", type=Path, help="also write the summaries to this new file")
    args = parser.parse_args()
    if not args.runs and not args.traces:
        parser.error("give runs to summarise, or --traces RUN_A RUN_B")
    result: dict[str, Any] = {"runs": [summarise(run) for run in args.runs]}
    if args.traces:
        result["traces"] = compare_traces(*args.traces)
    text = json.dumps(result, indent=1)
    print(text)
    if args.json:
        if args.json.exists():
            sys.exit(f"{args.json} exists; choose a new file.")
        args.json.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
