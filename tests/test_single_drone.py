"""Release checks for the single-drone integration example."""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_scenarios.targets import (  # noqa: E402
    load_fleet,
    scenario_name_from_argv,
)
from eo_scenarios.validation import ScenarioConfigError  # noqa: E402


class SingleDroneExampleTest(unittest.TestCase):
    def test_configuration_and_world_identify_the_same_single_target(self) -> None:
        fleet = load_fleet(ROOT, "single_drone")
        self.assertEqual(len(fleet.members), 1)
        member = fleet.members[0]
        self.assertEqual(member.member_id, "single_target")
        world = (ROOT / "worlds/single_drone.wbt").read_text(encoding="utf-8")
        self.assertIn(f"DEF {member.def_name} ", world)
        self.assertIn('"--scenario=single_drone"', world)
        self.assertIn('"--example=single_drone"', world)

    def test_path_is_deterministic_visible_and_above_ground(self) -> None:
        member = load_fleet(ROOT, "single_drone").members[0]
        for time_s in (0.0, 1.0, 3.0, 6.0, 9.0, 12.0):
            first = member.state_at(time_s)
            second = member.state_at(time_s)
            self.assertEqual(first, second)
            x, y, z = first.position_m
            self.assertGreater(z, 0.0)
            self.assertAlmostEqual(x, 24.0)
            self.assertLessEqual(abs(math.atan2(y, x)), math.radians(30.0))

    def test_scenario_argument_defaults_and_validates(self) -> None:
        self.assertEqual(scenario_name_from_argv([]), "multi_drone")
        self.assertEqual(scenario_name_from_argv(["--scenario=single_drone"]),
                         "single_drone")
        with self.assertRaises(ScenarioConfigError):
            scenario_name_from_argv(["--scenario=../private"])
        with self.assertRaises(ScenarioConfigError):
            scenario_name_from_argv([
                "--scenario=single_drone", "--scenario=multi_drone"])


if __name__ == "__main__":
    unittest.main()
