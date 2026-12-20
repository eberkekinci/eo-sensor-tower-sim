"""Camera catalog edits shared by tests.

Every shipped camera zooms (EOT1 v2 reports all three active FOVs). Tests of the
fixed-FOV path build a catalog where one camera keeps a single FOV for the run.
"""

from __future__ import annotations

from typing import Any


def fix_camera(sensors: dict[str, Any], name: str = "cam3", fov_deg: float = 8.0) -> dict[str, Any]:
    """Make catalog camera `name` fixed at `fov_deg` in a sensors document, in place."""
    camera = sensors["cameras"][name]
    fov = camera["fov_horizontal_deg"]
    fov.pop("presets", None)
    fov.pop("default", None)
    fov["fixed"] = fov_deg
    camera["fov_commandable"] = False
    return sensors
