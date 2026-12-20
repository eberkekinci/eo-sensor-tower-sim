"""Check local scripted-pose truth and baseline run health (not tracking error)."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import re

import yaml

from eo_runtime.paths import project_root
from eo_acquisition.config_loader import load_layout
from eo_network.config import telemetry_entries
from eo_runtime.build_policy import compatible_run, load_build_policy
from eo_scenarios.targets import load_fleet


def check_run(root: Path, example: str, run: Path) -> dict:
    fleet = load_fleet(root, example)
    identity = json.loads((run / "run.json").read_text(encoding="utf-8"))
    duration = identity["duration_s"]
    checks = {
        "selected_scenario": identity["example"] == example,
        "eligible_runtime": compatible_run(identity, load_build_policy(root)),
        "baseline_fast_paced": identity["timing_profile"] == "baseline_25fps"
            and identity["paced"] and "--mode=fast" in identity["command"],
    }
    # Truth contains t=0 followed by each 8 ms step, rounded to six decimals.
    with (run / "ground_truth.csv").open(newline="", encoding="utf-8") as handle:
        truth = list(csv.DictReader(handle))
    steps = round(duration / .008)
    checks["truth_grid_complete"] = (abs(steps*.008-duration) < 1e-9
        and len(truth) == steps+1
        and all(abs(float(row["sim_time_s"])-i*.008) < 5e-7 for i,row in enumerate(truth)))
    errors = {}
    for member in fleet.members:
        maximum = 0.
        for row in truth:
            expected = member.position_at(float(row["sim_time_s"]))
            for axis, value in zip("xyz", expected):
                observed = float(row[f"{member.member_id}_{axis}_m"])
                if not math.isfinite(observed):
                    maximum = math.inf
                else:
                    maximum = max(maximum, abs(observed-value))
        errors[member.member_id] = maximum if truth and math.isfinite(maximum) else None
    checks["scripted_positions_match_current_configuration"] = bool(truth) and all(v is not None and v <= 5.1e-7 for v in errors.values())
    checks["vehicle_and_head_readbacks_finite"] = bool(truth) and all(
        all(math.isfinite(float(row[f"{label}_{axis}_m"])) for axis in "xyz")
        and all(math.isfinite(float(row[f"{label}_r{i}c{j}"])) for i in range(3) for j in range(3))
        for row in truth for label in ("vehicle", "sensor_head"))
    with (run / "operator/queue_stats.csv").open(newline="", encoding="utf-8") as handle:
        queues = list(csv.DictReader(handle))
    layout = load_layout(root)
    cameras = {name: layout.cameras[name] for name in layout.placed_cameras()}
    expected_streams = {*cameras, "lrf_range",
                        "payload_imu", "vehicle_imu", "pan_tilt_state", "gimbal_state",
                        "sensor_geometry"}
    geometry_period_s = float(telemetry_entries(yaml.safe_load(
        (root / "config/network.yaml").read_text(encoding="utf-8"))["network"])["sensor_geometry"]["period_s"])
    steps = round(duration * 125)           # baseline 8 ms steps
    # Geometry is published on the first step, then every period, on the step grid.
    counts = {**{name: round(duration * 1000 / camera.section["sampling_period_ms"])
                 for name, camera in cameras.items()},
              "lrf_range": round(duration * 25),
              "sensor_geometry": math.ceil(steps / round(geometry_period_s * 125))}
    checks["exact_acquisition_counts_bounded_empty_queues"] = (
        len(queues) == len(expected_streams) and {row["stream"] for row in queues} == expected_streams) and all(
        int(row["published"]) == counts.get(row["stream"], steps)
        and int(row["published"]) == int(row["consumed"])
        and int(row["depth"]) == 0
        and int(row["high_water_mark"]) <= int(row["capacity"])
        and int(row["dropped_oldest"]) == 0 and int(row["consumer_errors"]) == 0
        for row in queues)
    network = (run / "operator/network_summary.txt").read_text(encoding="utf-8")
    checks["clean_network_and_emitter"] = all(text in network for text in (
        "pipeline_shutdown_clean: True", "command_thread_joined_cleanly: True",
        "paced_emitter_enabled: True", "paced_emitter_joined_cleanly: True",
        "paced_emitter_dropped_batches: 0", "paced_emitter_invalidated: False"))
    checks["zero_sender_errors"] = bool(re.search(r"\berrors=", network)) and all(
        int(value) == 0 for value in re.findall(r"\berrors=(\d+)", network))
    scene = (run / "scene_summary.txt").read_text(encoding="utf-8")
    checks["completed_without_invalidation"] = (f"completed_sim_time_s: {duration:.6f}" in scene
        and "INVALIDATED" not in scene and "invalidated: True" not in scene)
    warnings = [line for line in (run / "webots.log").read_text(encoding="utf-8", errors="replace").splitlines()
                if re.search(r"\b(?:WARNING|ERROR|Traceback)\b", line)]
    checks["no_runtime_warnings"] = not warnings
    return dict(checks=checks, scripted_position_max_abs_error_m=errors, warnings=warnings,
                truth_rows=len(truth), identity=identity, scored_acceptance_run=False,
                note="Scripted target columns are Supervisor commands; vehicle/head are readbacks. "
                     "Use receive_streams.py for independent complete-video/telemetry evidence. "
                     "This is not a visual, timing-gate or tracking-error score.")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("example", help="Current scenario name used for the run.")
    parser.add_argument("run", type=Path, help="Completed baseline output directory launched with --truth.")
    parser.add_argument("--write-json", type=Path, help="New report file; existing files are refused.")
    args = parser.parse_args()
    try:
        report = check_run(project_root(), args.example, args.run.resolve())
        if args.write_json:
            args.write_json.parent.mkdir(parents=True, exist_ok=True)
            with args.write_json.open("x", encoding="utf-8") as handle:
                json.dump(report, handle, indent=2); handle.write("\n")
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.exit(2, f"Scenario check failed: {error}\n")
    print(json.dumps(report, indent=2))
    return 0 if all(report["checks"].values()) else 1
