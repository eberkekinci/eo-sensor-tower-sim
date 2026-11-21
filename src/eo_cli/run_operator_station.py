"""Launch the operator station: manual console and measurement tracker in one app.

Commands and simulator status use this terminal; the window shows the selected
camera and its symbology. Start the simulator first (scripts/run_example.py NAME).
"""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import importlib
import json
import math
from pathlib import Path
import shutil
import uuid
import yaml
from eo_runtime.host import stdin_is_interactive, venv_python_hint
from eo_runtime.paths import project_root


def main() -> int:
    root = project_root()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=root / "example_apps/tracker/config/tracker.yaml",
                        help="Receive/UI configuration shared with the tracker app.")
    parser.add_argument("--tracker", choices=("csrt", "kcf"))
    parser.add_argument("--timing-profile", choices=("baseline_25fps", "camera_50fps"), default="baseline_25fps",
                        help="Must match the simulator launcher.")
    parser.add_argument("--output", type=Path, help="New output directory; existing paths are refused.")
    parser.add_argument("--headless-seconds", type=float, default=0,
                        help="Unattended run with no window or key input: acquire the centred box, "
                             "run N wall seconds, then STOP and exit.")
    args = parser.parse_args()
    if not math.isfinite(args.headless_seconds) or args.headless_seconds < 0:
        parser.error("--headless-seconds must be finite and nonnegative")
    headless = args.headless_seconds > 0
    if not headless and not stdin_is_interactive():
        parser.exit(2, "The operator station takes commands from an interactive terminal "
                       "(stdin is not a TTY or console); use --headless-seconds for an unattended run.\n")
    config = args.config.resolve()
    try:
        from eo_runtime.preflight import check_station
        check_station(root, config, args.timing_profile, headless=headless)
    except (ValueError, OSError, RuntimeError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.exit(2, f"Operator station preflight failed: {error}\n")
    # Delayed so base setup and --help do not require OpenCV.
    try:
        module = importlib.import_module("operator_station.app")
    except ModuleNotFoundError as error:
        install = f'{venv_python_hint()} -m pip install -e ".[tracker]"'
        if error.name == "cv2":
            parser.exit(2, f"Install the optional tracker extra with {install}\n")
        if error.name == "operator_station":
            parser.exit(2, f"Re-run {install} so the editable install maps the new operator_station package.\n")
        raise
    try:
        output = (args.output or root / "outputs" / (
            f"{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}_station_{uuid.uuid4().hex[:8]}")).resolve()
        output.mkdir(parents=True, exist_ok=False)
        shutil.copyfile(config, output / "config.yaml")
        from eo_operator.config import load_operator_config
        from eo_tracking.measurement import TRACKER_VERSION
        operator = load_operator_config(root)
        (output / "run.json").write_text(json.dumps({
            "application": "operator_station", "timing_profile": args.timing_profile,
            "measurement_interface": TRACKER_VERSION, "operator_codec": operator.codec,
            "operator_endpoint": f"{operator.bind_host}:{operator.port}",
            "tracker": args.tracker, "headless_seconds": args.headless_seconds,
            "opencv_version": module.cv2.__version__, "config": str(config),
            "project_root": str(root)}, indent=2) + "\n", encoding="utf-8")
    except (OSError, ValueError) as error:
        parser.exit(2, str(error) + "\n")
    argv = ["--config", str(config), "--timing-profile", args.timing_profile, "--output", str(output)]
    if args.tracker:
        argv += ["--tracker", args.tracker]
    if headless:
        argv += ["--headless-seconds", str(args.headless_seconds)]
    mode = f"headless {args.headless_seconds:g} s" if headless else "interactive"
    print(f"Operator station: {mode}; {args.timing_profile}; outputs: {output}", flush=True)
    status = module.main(argv)
    print(f"Outputs: {output}")
    return status
