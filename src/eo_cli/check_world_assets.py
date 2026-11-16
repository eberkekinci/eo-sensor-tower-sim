"""Check declared PROTO dependencies without starting Webots."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
from eo_runtime.assets import inspect_world_assets
from eo_runtime.paths import project_root


def main() -> int:
    root = project_root()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("worlds", nargs="*", type=Path, help="World paths; default: all non-hidden worlds in this checkout.")
    parser.add_argument("--no-network", action="store_true", help="Check local files and Webots' cache only.")
    parser.add_argument("--cache-dir", type=Path, help="Inspect a different Webots cache without modifying it.")
    parser.add_argument("--webots-home", type=Path, help="Resolve webots:// references against this installation.")
    parser.add_argument("--timeout", type=float, help="Network timeout seconds, overriding config/assets.json for this check.")
    parser.add_argument("--write-json", type=Path, help="Write a new report file; existing files are refused.")
    args = parser.parse_args()
    worlds = args.worlds or sorted(path for path in (root / "worlds").glob("*.wbt") if not path.name.startswith("."))
    try:
        report = inspect_world_assets(root, worlds, webots_home=args.webots_home,
                                      cache_dir=args.cache_dir, allow_network=not args.no_network,
                                      timeout_s=args.timeout)
        if args.write_json:
            args.write_json.parent.mkdir(parents=True, exist_ok=True)
            with args.write_json.open("x", encoding="utf-8") as handle:
                json.dump(report, handle, indent=2); handle.write("\n")
    except (OSError, ValueError) as error:
        parser.exit(2, f"Asset check failed: {error}\n")
    for item in report["dependencies"]:
        print(f"{item['status'].upper():18} {item['reference']}")
        if not item["ok"]:
            print(f"  {item.get('detail', '')} {item.get('consequence', '')}")
    print(f"Assets {'OK' if report['ok'] else 'UNAVAILABLE'}: {report['checked_local_files']} local files, {report['remote_dependencies']} remote PROTOs.")
    print(report["scope"])
    return 0 if report["ok"] else 1
