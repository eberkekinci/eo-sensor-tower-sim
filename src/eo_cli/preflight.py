"""Check prerequisites for a selected operation before launch."""
import argparse
from pathlib import Path
import subprocess
import yaml
from eo_runtime.paths import project_root
from eo_runtime.preflight import check_operation

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("setup", "build", "check", "run", "manual", "tracker", "station"))
    parser.add_argument("example", nargs="?")
    parser.add_argument("--config", type=Path, help="Tracker configuration path (tracker and station).")
    parser.add_argument("--timing-profile", choices=("baseline_25fps", "camera_50fps"), default="baseline_25fps")
    args = parser.parse_args()
    if args.example and args.operation != "run":
        parser.error("Only run accepts an example name")
    if args.config and args.operation not in ("tracker", "station"):
        parser.error("--config is for tracker and station preflight")
    try:
        result = check_operation(project_root(), args.operation, args.example, args.config, args.timing_profile)
    except (ValueError, OSError, RuntimeError, KeyError, TypeError, yaml.YAMLError, subprocess.SubprocessError) as error:
        parser.exit(2, f"Preflight failed ({args.operation}): {error}\n")
    print(f"Preflight OK: {args.operation}" + (f" {args.example}" if args.example else ""))
    if "local" in result:
        local = result["local"]
        print(f"Actual Webots: {local['version']}\nHome: {local['webots_home']}")
    print("Port checks are snapshots; each operation rechecks its owned endpoints at startup.")
    return 0
