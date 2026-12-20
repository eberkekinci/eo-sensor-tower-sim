"""Golden snapshot of the dual-tower example layout (tests/data/dual_tower_layout.yaml).

Records what the example turns into: the frame tree and its wire encoding,
the managed EoSensorTower fields of both towers, the tower nodes the launcher
writes into the shipped worlds, every tower's ports, each tower's stream keys
and the placement envelopes. Recorded in configurable-towers session 06.

Regenerate only on purpose, with owner approval:
    EO_REGENERATE_GOLDENS=1 .venv/bin/python tests/dual_tower_golden.py
"""
from __future__ import annotations

import json
import os
import shutil
import sys
import tempfile
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))
from eo_runtime.paths import set_project_root  # noqa: E402
set_project_root(ROOT)

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.config_loader import carried_cameras, load_layout, load_tower_acquisitions  # noqa: E402
from eo_network import wire  # noqa: E402
from eo_network.config import TOWER_TELEMETRY_STREAMS, load_network_config, port_table  # noqa: E402
from eo_operator.config import load_operator_config  # noqa: E402
from eo_runtime import geometry, placement  # noqa: E402
from tower_layout_golden import encoded, plain  # noqa: E402

GOLDEN = ROOT / "tests/data/dual_tower_golden.json"
LAYOUT = ROOT / "tests/data/dual_tower_layout.yaml"
WORLDS = ("single_drone", "multi_drone", "moving_cars", "dual_drone")


def dual_root(directory: Path, layout: Path = LAYOUT) -> Path:
    """A copy of config/ under `directory` with the towers of `layout` (default: the dual example)."""
    shutil.copytree(ROOT / "config", directory / "config")
    path = directory / "config/towers.yaml"
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    document["towers"] = yaml.safe_load(layout.read_text(encoding="utf-8"))["towers"]
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return directory


def bracket_lines(text: str) -> list[str]:
    """The launcher's bracket nodes (DEF EO_TOWER_BRACKET_*) in a launch world, line by line."""
    lines, depth = [], 0
    for line in text.splitlines():
        if depth == 0 and "DEF EO_TOWER_BRACKET_" not in line:
            continue
        lines.append(line.strip())
        depth += line.count("{") - line.count("}")
    return lines


def snapshot(layout_path: Path = LAYOUT, brackets: bool = False) -> dict[str, Any]:
    """The golden record of `layout_path`; `brackets` adds the stacked towers'
    bracket nodes from each launch world (tests/stacked_tower_golden.py)."""
    with tempfile.TemporaryDirectory() as tmp:
        root = dual_root(Path(tmp), layout_path)
        layout = load_layout(root)
        values = geometry.load_tower_geometry(root)
        payload = wire.encode_sensor_geometry(values.version, values.frames)
        worlds = {}
        for name in WORLDS:
            world = Path(tmp) / f"{name}.wbt"
            shutil.copyfile(ROOT / "worlds" / f"{name}.wbt", world)
            geometry.apply_vehicle_layout(world, root)
            text = world.read_text(encoding="utf-8")
            worlds[name] = {node: [line.strip() for line in text[start:end].splitlines() if line.strip()]
                            for node, (start, end) in geometry._world_towers(text, world).items()}
            if brackets:
                worlds[name]["brackets"] = bracket_lines(text)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        ports = port_table(network, tuple(t.port_block for t in layout.towers), load_operator_config(root).port)
        frames = values.frames
        return {
            "towers": [{"name": t.name, "cameras": list(t.cameras), "port_block": t.port_block,
                        "device_prefix": t.device_prefix, "frame_prefix": t.frame_prefix} for t in layout.towers],
            "geometry": {"version": values.version, "frames": plain(frames),
                         "payload": encoded(payload, wire.decode_sensor_geometry(payload))},
            "tower_proto_fields": plain(geometry.tower_proto_fields(root)),
            "launch_worlds": worlds,
            "ports": {str(block): plain(table) for block, table in ports.items()},
            "streams": {t.name: [dt.tower_stream(s, t.device_prefix)
                                 for s in (*layout.tower_cameras(t), *TOWER_TELEMETRY_STREAMS)]
                        for t in layout.towers},
            "devices": {t.name: [e.name for e in dt.tower_devices(layout.tower_cameras(t), t.device_prefix)]
                        for t in layout.towers},
            "placement": {
                "swept": {t.name: plain([placement.riding_envelope(layout, t, frames)] if t.mount.rides
                                        else placement.tower_parts(layout, t, frames)) for t in layout.towers},
                "home": {t.name: plain(placement.home_parts(layout, t, frames)) for t in layout.towers},
                "problems": placement.placement_problems(root),
            },
        }


def main() -> int:
    if os.environ.get("EO_REGENERATE_GOLDENS") != "1":
        print("Refusing to overwrite the goldens; set EO_REGENERATE_GOLDENS=1 to regenerate.")
        return 2
    GOLDEN.write_text(json.dumps(snapshot(), allow_nan=False, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    print(f"wrote {GOLDEN}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
