"""Scope guards for the current-profile camera anti-aliasing policy."""

from pathlib import Path
import unittest
from world_fixtures import BUILTIN_WORLD_NAMES


ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)


class CameraAntiAliasingTest(unittest.TestCase):
    def test_tower_exposes_one_setting_to_all_three_cameras(self) -> None:
        proto = (ROOT / "protos" / "EoSensorTower.proto").read_text(encoding="utf-8")
        self.assertIn("field SFBool cameraAntiAliasing                 FALSE", proto)
        self.assertEqual(
            proto.count("antiAliasing IS cameraAntiAliasing"),
            3,
            "all three EO cameras must share the same explicit rendering policy",
        )

    def test_current_release_world_opts_in(self) -> None:
        enabled = []
        for name in BUILTIN_WORLD_NAMES:
            world = ROOT / "worlds" / name
            if "cameraAntiAliasing TRUE" in world.read_text(encoding="utf-8"):
                enabled.append(world.name)
        self.assertEqual(
            sorted(enabled),
            list(BUILTIN_WORLD_NAMES),
        )


if __name__ == "__main__":
    unittest.main()
