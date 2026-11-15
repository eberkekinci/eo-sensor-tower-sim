"""Validate and render configurable stock Webots pedestrians for moving_cars."""
from __future__ import annotations

import math
from pathlib import Path
import re
from typing import Any

import yaml

BEGIN = "# BEGIN EO PEDESTRIANS (generated from config/moving_cars.yaml)"
END = "# END EO PEDESTRIANS"
NAME = re.compile(r"[a-z][a-z0-9_]*\Z")


def _number(value: Any, label: str, lower: float, upper: float) -> float:
    if type(value) not in (float, int) or not math.isfinite(value) or not lower <= value <= upper:
        raise ValueError(f"{label} must be finite and between {lower:g} and {upper:g}.")
    return float(value)


def load_pedestrians(scenario: Path) -> list[dict[str, Any]]:
    document = yaml.safe_load(scenario.read_text(encoding="utf-8"))
    raw = document.get("pedestrians") if isinstance(document, dict) else None
    if not isinstance(raw, list) or len(raw) != 6:
        raise ValueError(f"{scenario}: pedestrians must contain exactly six entries.")
    result = []
    used: set[str] = set()
    for index, entry in enumerate(raw):
        label = f"{scenario}: pedestrians[{index}]"
        if not isinstance(entry, dict) or set(entry) != {"name", "route", "speed_m_s", "waypoints_xy_m", "shirt_rgb", "pants_rgb"}:
            raise ValueError(f"{label}: expected name, route, speed_m_s, waypoints_xy_m, shirt_rgb, pants_rgb.")
        name = entry["name"]
        if not isinstance(name, str) or NAME.fullmatch(name) is None or name in used:
            raise ValueError(f"{label}.name must be unique lowercase snake case.")
        used.add(name)
        if entry["route"] not in ("sidewalk", "crossing"):
            raise ValueError(f"{label}.route must be sidewalk or crossing.")
        speed = _number(entry["speed_m_s"], f"{label}.speed_m_s", 0.3, 2.0)
        points = entry["waypoints_xy_m"]
        if not isinstance(points, list) or len(points) < 2:
            raise ValueError(f"{label}.waypoints_xy_m requires at least two points.")
        waypoints = []
        for point in points:
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError(f"{label}.waypoints_xy_m points must be [x, y].")
            waypoints.append(tuple(_number(value, f"{label}.waypoints_xy_m", -200, 200) for value in point))
        if any(math.dist(a, b) < 1.0 for a, b in zip(waypoints, waypoints[1:] + waypoints[:1])):
            raise ValueError(f"{label}.waypoints_xy_m contains a segment shorter than 1 m.")
        colors = {}
        for field in ("shirt_rgb", "pants_rgb"):
            value = entry[field]
            if not isinstance(value, list) or len(value) != 3:
                raise ValueError(f"{label}.{field} must contain three RGB values.")
            colors[field] = tuple(_number(component, f"{label}.{field}", 0, 1) for component in value)
        result.append({"name": name, "route": entry["route"], "speed_m_s": speed,
                       "waypoints_xy_m": waypoints, **colors})
    if sum(item["route"] == "crossing" for item in result) != 2:
        raise ValueError(f"{scenario}: exactly two pedestrians must use marked crossings.")
    return result


def _fmt(value: float) -> str:
    return f"{value:g}"


def render_pedestrians(specs: list[dict[str, Any]]) -> str:
    lines = [BEGIN]
    for index, spec in enumerate(specs):
        x, y = spec["waypoints_xy_m"][0]
        path = ", ".join(f"{_fmt(px)} {_fmt(py)}" for px, py in spec["waypoints_xy_m"])
        shirt = " ".join(_fmt(value) for value in spec["shirt_rgb"])
        pants = " ".join(_fmt(value) for value in spec["pants_rgb"])
        lines += [f"DEF EO_PEDESTRIAN{index} Pedestrian {{",
                  f"  translation {_fmt(x)} {_fmt(y)} 1.27",
                  f'  name "{spec["name"]}"',
                  "  controllerArgs [",
                  f'    "--trajectory={path}"',
                  f'    "--speed={_fmt(spec["speed_m_s"])}"',
                  "  ]",
                  f"  shirtColor {shirt}",
                  f"  pantsColor {pants}",
                  "}"]
    lines.append(END)
    return "\n".join(lines)


def apply_pedestrians(world: Path, specs: list[dict[str, Any]]) -> None:
    source = world.read_text(encoding="utf-8")
    match = re.search(re.escape(BEGIN) + r".*?" + re.escape(END), source, re.DOTALL)
    if match is None or source.count(BEGIN) != 1 or source.count(END) != 1:
        raise ValueError(f"{world}: expected exactly one generated pedestrian block.")
    world.write_text(source[:match.start()] + render_pedestrians(specs) + source[match.end():], encoding="utf-8")
