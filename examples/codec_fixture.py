#!/usr/bin/env python3
"""Create an isolated source copy for codec edits, or restore its original config.

This is a local tutorial fixture, not a reviewed-source exporter. It deliberately
copies local source customizations; distribution review remains a separate tool.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
SOURCE_DIRS = ("config", "controllers", "docs", "example_apps", "examples", "external",
               "native", "protos", "scripts", "src", "templates", "tests", "tools", "worlds")
SOURCE_FILES = (".gitignore", "AGENTS.md", "CLAUDE.md", "CITATION.cff", "LICENSE", "NOTICE",
                "README.md", "pyproject.toml", "requirements.txt", "release_allowlist.txt")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "restore"))
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    destination = args.destination.resolve()
    if args.action == "prepare":
        if destination == ROOT or destination in ROOT.parents:
            parser.error("destination must be a new directory, never the source or its ancestor")
        destination.mkdir(parents=True, exist_ok=False)
        for name in SOURCE_DIRS:
            shutil.copytree(ROOT / name, destination / name,
                            ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.egg-info", "generated", "*.wbproj", ".*.wbt"))
        for name in SOURCE_FILES:
            shutil.copy2(ROOT / name, destination / name)
        backup = destination / ".local/codec_tutorial"
        backup.mkdir(parents=True)
        config = destination / "config/network.yaml"
        shutil.copy2(config, backup / "network.yaml")
        data = config.read_text(encoding="utf-8")
        old = 'protocol: "eot1"'
        new = 'protocol: "eo_network.protocols.example_timestamped:TimestampedLrfProtocol"'
        old_command = 'command_protocol: "eot1"'
        new_command = 'command_protocol: "eo_network.protocols.example_timestamped:RateCommandProtocol"'
        if data.count(old) != 2 or data.count(old_command) != 1:
            # protocol: also occurs inside command_protocol:. Match complete lines below.
            raise ValueError("expected the default EOT1 codec settings; no config was changed")
        lines = data.splitlines(keepends=True)
        config.write_text("".join(line.replace(old_command, new_command) if line.lstrip().startswith(old_command)
                                  else line.replace(old, new) if line.lstrip().startswith(old) else line for line in lines), encoding="utf-8")
        (backup / "manifest.json").write_text(json.dumps({"source": str(ROOT), "network_sha256": hashlib.sha256((backup / "network.yaml").read_bytes()).hexdigest()}, indent=2) + "\n", encoding="utf-8")
        print(f"Prepared {destination}; create its own .venv, configure and build. Original source untouched.")
    else:
        backup = destination / ".local/codec_tutorial/network.yaml"
        manifest = json.loads((backup.parent / "manifest.json").read_text(encoding="utf-8"))
        if hashlib.sha256(backup.read_bytes()).hexdigest() != manifest["network_sha256"]:
            raise ValueError("backup checksum differs; preserve and inspect it")
        shutil.copy2(backup, destination / "config/network.yaml")
        print("Restored exact original config; restart the fixture and use --mode rates / --lrf-codec eot1.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
