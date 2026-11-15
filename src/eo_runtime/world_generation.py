#!/usr/bin/env python3
'Generate an exact temporary EO world for a selected timing profile.'

from __future__ import annotations

import argparse
from pathlib import Path
import re
import sys

from eo_runtime.paths import project_root
ROOT = project_root()

from eo_acquisition.timing_profiles import load_timing_profile  # noqa: E402

SOURCE_WORLD = ROOT / "worlds" / "multi_drone.wbt"


def generate_world(source: Path, destination: Path, profile_name: str) -> None:
    profile = load_timing_profile(ROOT, profile_name)
    text = source.read_text(encoding="utf-8")
    step_pattern = re.compile(r"(?m)^(\s*basicTimeStep\s+)\d+(\s*)$")
    text, step_count = step_pattern.subn(
        rf"\g<1>{profile.basic_time_step_ms}\g<2>", text, count=1)
    argument_pattern = re.compile(r'"--timing-profile=[^"]+"')
    text, argument_count = argument_pattern.subn(
        f'"--timing-profile={profile.name}"', text)
    if step_count != 1:
        raise RuntimeError(
            f"Expected exactly one WorldInfo basicTimeStep in {source}, found {step_count}.")
    if argument_count != 2:
        raise RuntimeError(
            f"Expected timing arguments for vehicle and Supervisor in {source}, "
            f"found {argument_count}.")
    destination.write_text(text, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--source", type=Path, default=SOURCE_WORLD)
    args = parser.parse_args()
    generate_world(args.source.resolve(), args.output.resolve(), args.profile)
    print(args.output.resolve())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
