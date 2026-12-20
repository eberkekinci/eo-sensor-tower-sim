#!/usr/bin/env python3
"""Score a live moving_cars measurement-control probe against operator and network logs.

The probe records the tower it probed; a copied tower's operator summary is
operator/<tower>/operator_summary.json. The network counts are vehicle-wide sums,
which only the probe feeds."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import re
import sys


# Direct maintainer entry point uses this checkout's editable install.
import sys
_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(_ROOT)
from eo_runtime.paths import project_root
ROOT = project_root()
from eo_runtime.build_policy import compatible_run, load_build_policy
from eo_runtime.host import is_webots_command


def score(run_dir: Path, probe_dir: Path) -> dict:
    identity = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    probe = json.loads((probe_dir / "control_probe.json").read_text(encoding="utf-8"))
    copied = run_dir / "operator" / str(probe.get("tower", "")) / "operator_summary.json"
    summary = copied if probe.get("tower") and copied.is_file() else run_dir / "operator/operator_summary.json"
    operator = json.loads(summary.read_text(encoding="utf-8"))
    network = (run_dir / "operator/network_summary.txt").read_text(encoding="utf-8")
    policy = load_build_policy(ROOT)

    def count(name: str) -> int:
        match = re.search(rf"(?m)^{re.escape(name)}: (\d+)$", network)
        if match is None:
            raise ValueError(f"network summary lacks {name}")
        return int(match.group(1))

    polled = count("commands_polled")
    applied = count("commands_accepted_by_safety_layer")
    stats = operator["operator"]
    checks = {
        "compatible_system_webots": is_webots_command(identity["command"][0])
                                    and compatible_run(identity, policy),
        "measurement_input_profile": identity["example"] == "moving_cars"
                                     and operator["profile"] == "measurement",
        # A fresh valid measurement acquires TRACKER automatically; the probe
        # never sends OP1 MODE, so this proves the automatic authority policy.
        "tracker_authority_observed": probe["mode_confirmed"]
                                      and "TRACKER" in probe["operator_modes"]
                                      and stats.get("authority_auto_tracker", 0) >= 1,
        "movement_applied": probe["peak_commanded_pan_rate_rad_s"] > 0.1
                            and probe["pan_change_rad"] > 0.3,
        "timeout_decay": stats.get("tracking_expired", 0) >= 1
                         and probe["timeout_decay_observed"]
                         and probe["settled_peak_commanded_pan_rate_rad_s"] < 0.01,
        "camera_1_fov_slew": math.isclose(probe["fov_cam1_final_deg"], 60.0,
                                           abs_tol=0.1),
        "one_invalid_measurement_refused": probe["bad_sent"]
                                           and polled == probe["tracker_sent"]
                                           and polled - stats["tracker_valid"] == 1,
        "all_valid_tracker_inputs_applied": stats["tracker_valid"]
                                            == stats["tracker_applied"] == applied,
        "operator_all_stop": probe["stop_sent"]
                             and operator["final"]["mode"] == "MANUAL",
        "clean_pipeline_shutdown": "pipeline_shutdown_clean: True" in network,
    }
    return {
        "status": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "webots_release_family": identity.get("webots_release_family"),
        "metrics": {
            "commands_polled": polled,
            "tracker_applied": applied,
            "measurements_sent": probe["measurements_sent"],
            "invalid_measurement_refused_before_motor_safety": polled - applied,
            "tracking_expired": stats.get("tracking_expired", 0),
            "pan_change_rad": probe["pan_change_rad"],
            "settled_peak_commanded_pan_rate_rad_s":
                probe["settled_peak_commanded_pan_rate_rad_s"],
            "fov_cam1_final_deg": probe["fov_cam1_final_deg"],
        },
        "note": "Existing manual_console PINGs can increase the aggregate operator "
                "refused count; the one-packet tracker gap isolates the invalid measurement.",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("probe_dir", type=Path)
    args = parser.parse_args()
    try:
        result = score(args.run_dir, args.probe_dir)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, f"Cannot score control probe: {error}\n")
    output = args.run_dir / "control_score.json"
    output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"{result['status']}: {output}")
    for name, passed in result["checks"].items():
        print(f"  {name}: {'PASS' if passed else 'FAIL'}")
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
