"""Checks for the copyable new-world template and scaffold command."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_scenarios.targets import build_fleet  # noqa: E402
from eo_cli.scaffold_world import render  # noqa: E402


class WorldTemplateTest(unittest.TestCase):
    def test_default_render_uses_common_controllers_and_matching_config(self) -> None:
        files = render("example_scene")
        world = files[ROOT / "worlds/example_scene.wbt"]
        config = files[ROOT / "config/scenarios/example_scene.yaml"]
        self.assertNotIn("__", world + config)
        self.assertIn('controller "eo_tower_controller"', world)
        self.assertIn('controller "eo_scene_supervisor"', world)
        self.assertIn('controller "target_idle"', world)
        self.assertEqual(world.count('"--timing-profile=baseline_25fps"'), 2)
        fleet = build_fleet(yaml.safe_load(config), "rendered template")
        self.assertEqual(len(fleet.members), 1)
        self.assertIn(f"DEF {fleet.members[0].def_name} ", world)

    def test_optional_controller_is_named_and_keeps_supervisor_motion_authority(self) -> None:
        files = render("example_scene", with_controller=True)
        controller_path = ROOT / "controllers/example_scene_target/example_scene_target.py"
        self.assertIn(controller_path, files)
        self.assertIn('controller "example_scene_target"',
                      files[ROOT / "worlds/example_scene.wbt"])
        controller = files[controller_path]
        self.assertIn("scene Supervisor remains the sole owner", controller)
        self.assertNotIn("setSFVec3f", controller)

    def test_unsafe_or_ambiguous_names_are_refused(self) -> None:
        for name in ("../escape", "UpperCase", "two-words", "", "_hidden"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                render(name)


if __name__ == "__main__":
    unittest.main()
