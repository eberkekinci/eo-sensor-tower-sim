"""Launch the preserved optional tracker with explicit mode, config and outputs."""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import importlib
import json
from pathlib import Path
import sys
import uuid
import yaml
from eo_runtime.host import venv_python_hint
from eo_runtime.paths import project_root

def main() -> int:
    root = project_root()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-mode", choices=("measurements", "rates"), default="measurements",
                        help="Match run_example.py --tracker-input; rates also requires explicit Tracker authority.")
    parser.add_argument("--config", type=Path, default=root / "example_apps/tracker/config/tracker.yaml")
    parser.add_argument("--tracker", choices=("csrt", "kcf"))
    parser.add_argument("--timing-profile", choices=("baseline_25fps", "camera_50fps"), default="baseline_25fps")
    parser.add_argument("--output", type=Path, help="New output directory; existing paths are refused.")
    parser.add_argument("--headless-seconds", type=float, default=0,
                        help="Existing measurement smoke mode; uses the graphics stack but does not show frames.")
    parser.add_argument("--headless-idle", action="store_true")
    args = parser.parse_args()
    if args.headless_seconds < 0 or not __import__("math").isfinite(args.headless_seconds):
        parser.error("--headless-seconds must be finite and nonnegative")
    if args.input_mode == "rates" and (args.headless_seconds or args.headless_idle
                                      or args.timing_profile != "baseline_25fps"):
        parser.error("The preserved rates app supports GUI baseline_25fps only.")
    if args.headless_idle and not args.headless_seconds:
        parser.error("--headless-idle requires --headless-seconds")
    try:
        from eo_runtime.preflight import check_tracker
        check_tracker(root, args.config.resolve(), args.timing_profile)
    except (ValueError, OSError, RuntimeError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.exit(2, f"Tracker preflight failed: {error}\n")
    # Optional import is delayed so base setup and --help do not require OpenCV.
    try:
        module = importlib.import_module("tracker.session13_app" if args.input_mode == "measurements" else "tracker.app")
    except ModuleNotFoundError as error:
        if error.name != "cv2":
            raise
        parser.exit(2, f'Install the optional tracker with {venv_python_hint()} -m pip install -e ".[tracker]"\n')
    try:
        from tracker.config import load_config
        load_config(args.config.resolve(), root, args.timing_profile)
        config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        output = (args.output or root / "outputs" / (
            f"{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}_tracker_{uuid.uuid4().hex[:8]}")).resolve()
        output.mkdir(parents=True, exist_ok=False)
        config["tracker"]["logging"]["calibration_log"] = str(output / "calibration_frames.csv")
        config["tracker"]["logging"]["event_log"] = str(output / "tracker_events.csv")
        if args.input_mode == "measurements":
            # Historical application identity retained separately from the EOM2 wire contract.
            config["tracker"]["interface_version"] = "eo-tracker-session13-measurements-v1"
        config_path = output / "config.yaml"
        config_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
        from eo_tracking.measurement import TRACKER_VERSION
        (output / "run.json").write_text(json.dumps({
            "input_mode": args.input_mode, "timing_profile": args.timing_profile,
            "application_interface": config["tracker"]["interface_version"],
            "measurement_interface": TRACKER_VERSION if args.input_mode == "measurements" else None,
            "opencv_version": module.cv2.__version__, "config": str(args.config.resolve()),
            "project_root": str(root)}, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError) as error:
        parser.exit(2, str(error) + "\n")
    forwarded = [str(config_path)]
    argv = [sys.argv[0], "--config", *forwarded]
    if args.tracker:
        argv += ["--tracker", args.tracker]
    if args.input_mode == "measurements":
        argv += ["--timing-profile", args.timing_profile]
        if args.headless_seconds:
            argv += ["--headless-seconds", str(args.headless_seconds)]
        if args.headless_idle:
            argv += ["--headless-idle"]
    print(f"Tracker: {args.input_mode}; {args.timing_profile}; outputs: {output}", flush=True)
    previous = sys.argv
    try:
        sys.argv = argv
        return module.main()
    finally:
        sys.argv = previous
