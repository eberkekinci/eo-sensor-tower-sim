#!/usr/bin/env python3
"""Score a complete moving_cars baseline run against approved pacing limits."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import re
import sys

import numpy as np
import yaml

# Direct maintainer entry point uses this checkout's editable install.
import sys
_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(_ROOT)
from eo_scenarios.paths import scenario_path
from eo_runtime.paths import project_root
from eo_acquisition.config_loader import load_layout  # noqa: E402
from eo_network.config import telemetry_entries
ROOT = project_root()
from eo_runtime.build_policy import compatible_run, load_build_policy
from eo_runtime.host import is_webots_command


def _key_values(path: Path) -> dict[str, str]:
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if ": " in line:
            key, value = line.split(": ", 1)
            values[key] = value
    return values


def score(directory: Path) -> dict:
    limits = yaml.safe_load((ROOT / "config/simulation.yaml").read_text(encoding="utf-8"))["simulation"]
    approved = limits["realtime_pacing"]["acceptance_limits"]
    traffic = yaml.safe_load(scenario_path(ROOT, "moving_cars").read_text(encoding="utf-8"))["traffic"]
    identity = json.loads((directory / "run.json").read_text(encoding="utf-8"))
    scene = _key_values(directory / "scene_summary.txt")
    network_summary_path = directory / "operator/network_summary.txt"
    network_summary = network_summary_path.read_text(encoding="utf-8")
    network_status = _key_values(network_summary_path)
    with (directory / "operator/queue_stats.csv").open(newline="", encoding="utf-8") as file:
        queues = {row["stream"]: row for row in csv.DictReader(file)}
    with (directory / "pacing.csv").open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    release = np.array([float(row["release_rel_s"]) for row in rows])
    deadline = np.array([float(row["deadline_rel_s"]) for row in rows])
    lateness = np.array([float(row["lateness_ms"]) for row in rows])
    if len(rows) < 2:
        raise ValueError("Pacing CSV needs at least two releases.")
    step_ms = int(scene["simulation_step_ms"])
    duration = float(identity["duration_s"])
    expected_steps = round(duration * 1000 / step_ms)
    if not math.isclose(expected_steps * step_ms / 1000, duration, abs_tol=1e-9):
        raise ValueError("Requested duration does not align to the simulation step.")
    step_jitter = np.abs(np.diff(release) * 1000 - step_ms)
    # Cameras/LRF sample every fifth baseline step; all other streams sample
    # every step and are covered by step jitter.
    camera_period_steps = 40 // step_ms
    camera_releases = release[camera_period_steps - 1::camera_period_steps]
    sample_jitter = np.abs(np.diff(camera_releases) * 1000 - 40)
    metrics = {
        "completed_sim_time_s": float(scene.get("completed_sim_time_s", "nan")),
        "observed_realtime_factor": float(scene.get("observed_realtime_factor", "nan")),
        "released_steps": len(rows),
        "max_abs_cumulative_drift_ms": float(np.max(np.abs(lateness))),
        "final_drift_ms": float(lateness[-1]),
        "drift_slope_ms_per_min": float(np.polyfit(deadline / 60, lateness, 1)[0]),
        "step_p99_jitter_ms": float(np.percentile(step_jitter, 99)),
        "step_max_jitter_ms": float(np.max(step_jitter)),
        "sample_p99_jitter_ms": float(np.percentile(sample_jitter, 99)),
        "sample_max_jitter_ms": float(np.max(sample_jitter)),
        "max_lateness_ms": float(np.max(lateness)),
        "missed_deadlines": int(np.count_nonzero(lateness > approved["max_lateness_ms"])),
        "invalidations": int(scene["invalidated"]),
    }
    failures = []

    def require(condition: bool, message: str) -> None:
        if not condition:
            failures.append(message)

    policy = load_build_policy(ROOT)
    arrival_policy = limits["realtime_pacing"]["arrival_spacing"]
    require(arrival_policy["enforced"] is True,
            "arrival spacing policy is not enforced")
    arrival_path = directory.parent / "arrival_score.json"
    if arrival_path.is_file():
        arrival = json.loads(arrival_path.read_text(encoding="utf-8"))
        require(arrival.get("status") == "PASS" and not arrival.get("failures"),
                "kernel wire arrival gate failed")
        require(arrival.get("timestamp_source") == "Linux SO_TIMESTAMPNS",
                "wire arrival score lacks kernel timestamps")
    else:
        arrival = None
        require(False, "kernel wire arrival score is missing (kernel timestamps need Linux; "
                       "runs on other systems are non-certifying)")
    require(duration in (120.0, 600.0, 1800.0),
            "duration is not a 120-second, 10-minute, or 30-minute acceptance gate")
    require(identity.get("example") == "moving_cars", "wrong example")
    require(identity.get("timing_profile") == "baseline_25fps", "wrong timing profile")
    require(identity.get("paced") is True, "run was not paced")
    require(compatible_run(identity, policy), f"run did not use the configured Webots release {policy.release_family}")
    require(is_webots_command(identity.get("command", [None])[0]), "system webots command was not used")
    require(len(identity.get("pedestrians", [])) == 6, "six pedestrians were not configured")
    require(identity.get("sumo", {}).get("settings") == traffic,
            "SUMO traffic settings differ from the candidate configuration")
    require(scene["pacing"] == "paced", "Supervisor did not pace")
    require(metrics["completed_sim_time_s"] == duration, "run did not complete requested simulation time")
    require(metrics["released_steps"] == expected_steps, "pacing step count is wrong")
    require(metrics["invalidations"] == 0, "pacing invalidated")
    low, high = approved["paced_realtime_factor_range"]
    require(low <= metrics["observed_realtime_factor"] <= high, "paced realtime factor outside range")
    for key in ("max_abs_cumulative_drift_ms", "step_p99_jitter_ms", "step_max_jitter_ms",
                "sample_p99_jitter_ms", "sample_max_jitter_ms", "max_lateness_ms"):
        require(metrics[key] <= approved[key], f"{key} exceeded limit")
    require(abs(metrics["drift_slope_ms_per_min"]) <= approved["max_abs_drift_slope_ms_per_min"],
            "drift slope exceeded limit")
    require(metrics["missed_deadlines"] <= approved["max_missed_deadlines"],
            "missed-deadline count exceeded limit")
    # Only the cameras a tower carries stream (config/towers.yaml).
    carried = load_layout(ROOT).placed_cameras()
    expected_counts = {**dict.fromkeys(carried, duration * 25), "lrf_range": duration * 25,
                       "payload_imu": duration * 125, "vehicle_imu": duration * 125,
                       "pan_tilt_state": duration * 125, "gimbal_state": duration * 125}
    # The static frame tree repeats on its own integer step grid, from the first step.
    geometry_period_s = float(telemetry_entries(yaml.safe_load(
        (ROOT / "config/network.yaml").read_text(encoding="utf-8"))["network"])["sensor_geometry"]["period_s"])
    expected_counts["sensor_geometry"] = math.ceil(expected_steps / round(geometry_period_s * 1000 / step_ms))
    if arrival is not None:
        required_wire = {f"{name}_metadata" if name.startswith("cam") else name:
                         int(count) for name, count in expected_counts.items()}
        wire_streams = arrival.get("streams", {})
        require(set(wire_streams) == set(required_wire), "wire arrival stream set is wrong")
        for name, expected in required_wire.items():
            observed = wire_streams.get(name, {})
            require(observed.get("received") == expected and observed.get("expected") == expected,
                    f"{name} wire arrival sample count wrong")
            require(observed.get("sequence_gaps") == 0 and observed.get("missing_samples") == 0
                    and observed.get("malformed") == 0, f"{name} wire arrival loss")
            minimum = observed.get("min_kernel_arrival_interval_ms")
            floor = (20.0 if name.endswith("_metadata") or name == "lrf_range" else
                     float(arrival_policy["min_arrival_interval_ms"]))
            require(isinstance(minimum, (int, float)) and minimum >= floor,
                    f"{name} wire arrival spacing below {floor:g} ms")
            require(observed.get("stacked_pair_fraction", 1.0) <=
                    float(arrival_policy["max_stacked_pair_fraction"]),
                    f"{name} wire arrival stacked-pair fraction exceeded limit")
    require(network_status.get("paced_emitter_enabled") == "True",
            "paced emitter was not enabled")
    require(network_status.get("paced_emitter_joined_cleanly") == "True",
            "paced emitter did not join")
    require(network_status.get("paced_emitter_released_batches") == str(expected_steps),
            "paced emitter batch count wrong")
    require(network_status.get("paced_emitter_released_samples") ==
            str(int(sum(expected_counts.values()))), "paced emitter sample count wrong")
    require(network_status.get("paced_emitter_dropped_batches") == "0",
            "paced emitter dropped batches")
    require(network_status.get("paced_emitter_invalidated") == "False",
            "paced emitter invalidated")
    try:
        minimum_spacing_ms = float(network_status["paced_emitter_min_release_interval_ms"])
    except (KeyError, ValueError):
        minimum_spacing_ms = float("nan")
    require(minimum_spacing_ms >= 6.0, "paced emitter release spacing below 6 ms")
    require(network_status.get("paced_emitter_stacked_pairs") == "0",
            "paced emitter stacked pairs")
    metrics["paced_emitter_min_release_interval_ms"] = minimum_spacing_ms
    for name, expected in expected_counts.items():
        row = queues.get(name)
        require(row is not None, f"missing queue {name}")
        if row is not None:
            for field in ("published", "delivered", "consumed"):
                require(int(row[field]) == expected, f"{name} {field} count wrong")
            require(int(row["dropped_oldest"]) == 0, f"{name} dropped samples")
            require(int(row["consumer_errors"]) == 0, f"{name} consumer errors")
    require("pipeline_shutdown_clean: True" in network_summary,
            "pipeline did not shut down cleanly")
    require(not re.search(r"\berrors=[1-9]\d*", network_summary),
            "network sender or consumer error")
    require(not re.search(r"(?im)\b(?:warning|error):", (directory / "webots.log").read_text(encoding="utf-8", errors="replace")),
            "Webots warning or error")
    return {"status": "PASS" if not failures else "FAIL", "directory": str(directory),
            "webots_release_family": identity.get("webots_release_family"), "duration_s": duration,
            "metrics": metrics, "failures": failures,
            "note": "Paced emitter release and kernel-stamped wire arrival spacing are enforced."}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    try:
        result = score(args.directory.resolve())
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, f"Cannot score run: {error}\n")
    path = args.directory / "pacing_score.json"
    path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"{result['status']}: {path}")
    for name, value in result["metrics"].items():
        print(f"  {name}: {value}")
    for failure in result["failures"]:
        print(f"  FAIL: {failure}")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
