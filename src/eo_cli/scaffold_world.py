#!/usr/bin/env python3
"""Create a new example from templates/new_world without overwriting files."""
from __future__ import annotations

import argparse
from pathlib import Path
import re

from eo_runtime.host import venv_python_hint
from eo_runtime.paths import project_root
ROOT = project_root()
TEMPLATE = ROOT / "templates" / "new_world"
NAME = re.compile(r"^[a-z][a-z0-9_]*$")


def render(name: str, with_controller: bool = False) -> dict[Path, str]:
    if not NAME.fullmatch(name):
        raise ValueError("name must contain lowercase letters, digits, and underscores")
    target_def = "TARGET_" + name.upper()
    controller = f"{name}_target" if with_controller else "target_idle"
    replacements = {
        "__EXAMPLE__": name,
        "__TARGET_DEF__": target_def,
        "__TARGET_CONTROLLER__": controller,
    }

    def apply(path: Path) -> str:
        text = path.read_text(encoding="utf-8")
        for token, value in replacements.items():
            text = text.replace(token, value)
        if re.search(r"__[A-Z][A-Z_]+__", text):
            raise ValueError(f"unreplaced template token in {path}")
        return text

    files = {
        ROOT / "worlds" / f"{name}.wbt": apply(TEMPLATE / "world.wbt.in"),
        ROOT / "config" / "scenarios" / f"{name}.yaml": apply(TEMPLATE / "config.yaml.in"),
    }
    if with_controller:
        files[ROOT / "controllers" / controller / f"{controller}.py"] = apply(
            TEMPLATE / "controller.py.in")
    return files


def scaffold(name: str, with_controller: bool = False) -> tuple[Path, ...]:
    files = render(name, with_controller)
    legacy = ROOT / "config" / f"{name}.yaml"
    if legacy.exists():
        raise FileExistsError(f"refusing ambiguous scenario alongside legacy config: {legacy}")
    existing = [path for path in files if path.exists()]
    if existing:
        raise FileExistsError("refusing to overwrite: " + ", ".join(map(str, existing)))
    for path, text in files.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    return tuple(files)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name")
    parser.add_argument("--with-controller", action="store_true",
                        help="Target-local visuals/devices only; the common Supervisor owns poses.")
    args = parser.parse_args()
    try:
        paths = scaffold(args.name, args.with_controller)
    except (ValueError, OSError) as error:
        parser.exit(2, f"{error}\n")
    for path in paths:
        print(path.relative_to(ROOT))
    print(f"Check: {venv_python_hint()} scripts/preflight.py run {args.name}")
    print(f"Run: {venv_python_hint()} scripts/run_example.py {args.name} --truth")
    print("Guide: docs/tutorials/create-a-world.md; local validation does not approve export.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
