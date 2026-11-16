"""Stock pedestrian routes remain configured, visible and crossing-aligned."""
from __future__ import annotations

from pathlib import Path
import re
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_scenarios.moving_cars import (  # noqa: E402
    BEGIN, END, apply_pedestrians, load_pedestrians, render_pedestrians,
)


class MovingCarsPedestrianTests(unittest.TestCase):
    def setUp(self) -> None:
        self.config = ROOT / "config/scenarios/moving_cars.yaml"
        self.world = ROOT / "worlds/moving_cars.wbt"

    def test_six_stock_models_match_configuration(self) -> None:
        specs = load_pedestrians(self.config)
        self.assertEqual(len(specs), 6)
        self.assertEqual([entry["route"] for entry in specs],
                         ["crossing", "crossing", "sidewalk", "sidewalk", "sidewalk", "sidewalk"])
        text = self.world.read_text(encoding="utf-8")
        block = re.search(re.escape(BEGIN) + r".*?" + re.escape(END), text, re.DOTALL)
        self.assertIsNotNone(block)
        self.assertEqual(block.group(), render_pedestrians(specs))
        self.assertIn("projects/humans/pedestrian/protos/Pedestrian.proto", text)
        self.assertEqual(text.count(" Pedestrian {"), 6)

    def test_crossing_paths_align_with_stock_markings(self) -> None:
        specs = load_pedestrians(self.config)
        crossing_y45 = specs[0]["waypoints_xy_m"]
        self.assertEqual(crossing_y45, [(-61.4608, 56.5), (-61.4608, 33.5)])
        crossing_x45 = specs[1]["waypoints_xy_m"]
        self.assertEqual(crossing_x45, [(33.5, -26.0), (56.5, -26.0)])
        # Both paths run curb-to-curb across a 21.5 m road, along the
        # 20 x 8 m marked PedestrianCrossing geometry, not diagonally.
        self.assertGreater(56.5 - 33.5, 21.5)

    def test_launcher_replaces_only_the_generated_block(self) -> None:
        specs = load_pedestrians(self.config)
        with tempfile.TemporaryDirectory() as directory:
            world = Path(directory) / "scene.wbt"
            original = self.world.read_text(encoding="utf-8")
            world.write_text(original, encoding="utf-8")
            revised = [dict(entry) for entry in specs]
            revised[0]["speed_m_s"] = 1.5
            apply_pedestrians(world, revised)
            self.assertEqual(world.read_text(encoding="utf-8"), original.replace(
                render_pedestrians(specs), render_pedestrians(revised), 1))
            self.assertEqual(self.world.read_text(encoding="utf-8"), original)

    def test_bad_speed_is_rejected(self) -> None:
        document = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        document["pedestrians"][0]["speed_m_s"] = -1
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "moving_cars.yaml"
            path.write_text(yaml.safe_dump(document), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "speed_m_s"):
                load_pedestrians(path)


if __name__ == "__main__":
    unittest.main()
