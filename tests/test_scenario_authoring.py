"""Authoring declarations must select actual consumers, independent of scene name."""
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import yaml
from eo_runtime.paths import set_project_root
ROOT = Path(__file__).resolve().parents[1]
set_project_root(ROOT)
from eo_cli import configure, run_example, scaffold_world
from eo_runtime import preflight
from eo_scenarios.paths import declares_city_scene, validate_world_bindings
from eo_scenarios.targets import load_fleet


class AuthoringTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / "config/scenarios").mkdir(parents=True)
        (self.root / "config/controllers").mkdir()
        for name in ("assets.json", "gimbal.yaml", "network.yaml", "operator.json", "pipeline.yaml",
                     "propeller_animation.json", "runtime.json", "sensors.yaml",
                     "simulation.yaml", "timing_profiles.yaml", "tracking_control.json",
                     "scenarios/single_drone.yaml", "scenarios/multi_drone.yaml",
                     "scenarios/moving_cars.yaml", "controllers/pid.json"):
            shutil.copy2(ROOT / "config" / name, self.root / "config" / name)
        (self.root / "worlds").mkdir()
        (self.root / "protos/generated").mkdir(parents=True)
        (self.root / "protos/generated/AnimatedMavic.proto").touch()

    def copy_city(self):
        self.world = self.root / "worlds/my_city.wbt"
        self.world.write_text((ROOT / "worlds/moving_cars.wbt").read_text(encoding="utf-8").replace(
            "--example=moving_cars", "--example=my_city").replace(
            "--scenario=moving_cars", "--scenario=my_city"), encoding="utf-8")
        self.scenario = self.root / "config/scenarios/my_city.yaml"
        shutil.copy2(ROOT / "config/scenarios/moving_cars.yaml", self.scenario)

    def test_copied_city_preflight_initializes_traffic_pedestrians_and_sumo(self):
        self.copy_city()
        data = yaml.safe_load(self.scenario.read_text(encoding="utf-8"))
        data["traffic"].update(seed=7, step_ms=40, max_vehicles=5, traci_port=8874)
        data["pedestrians"][0]["speed_m_s"] = 1.5
        self.scenario.write_text(yaml.safe_dump(data), encoding="utf-8")
        with patch.object(configure, "read_local", return_value={"webots_home":"/eligible"}), \
                patch.object(preflight, "check_controller_python"), \
                patch.object(preflight, "require_world_assets"), \
                patch.object(preflight, "require_native"), \
                patch.object(preflight, "require_free_endpoints"), \
                patch.object(run_example, "check_sumo_runtime", return_value={"home":"/sumo"}) as sumo:
            result = preflight.check_run(self.root, "my_city")
        self.assertEqual(result["traffic"], data["traffic"])
        self.assertEqual(result["pedestrians"][0]["speed_m_s"], 1.5)
        sumo.assert_called_once_with(Path("/eligible"), 8874)
        run_example.apply_traffic_settings(self.world, result["traffic"])
        from eo_scenarios.moving_cars import apply_pedestrians
        apply_pedestrians(self.world, result["pedestrians"])
        self.assertIn('"--speed=1.5"', self.world.read_text(encoding="utf-8"))
        self.assertIn("  seed 7", self.world.read_text(encoding="utf-8"))

    def test_partial_city_copies_fail_instead_of_ignoring_settings(self):
        self.copy_city()
        original = yaml.safe_load(self.scenario.read_text(encoding="utf-8"))
        for missing in ("traffic", "pedestrians"):
            with self.subTest(missing=missing):
                data = dict(original); del data[missing]
                self.scenario.write_text(yaml.safe_dump(data), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "together"):
                    declares_city_scene(self.scenario, self.world)
        self.scenario.write_text(yaml.safe_dump(original), encoding="utf-8")
        source = self.world.read_text(encoding="utf-8")
        for text in (source.replace("SumoInterface {", "OtherInterface {"),
                     source.replace("city_net", "city_traffic_net"),
                     source.replace("# END EO PEDESTRIANS", "# removed")):
            self.world.write_text(text, encoding="utf-8")
            with self.assertRaises(ValueError):
                declares_city_scene(self.scenario, self.world)

    def test_target_cannot_reuse_a_rig_def(self):
        self.copy_city()
        with self.assertRaisesRegex(ValueError, "reserved rig"):
            validate_world_bindings(self.world, "my_city", ("PIONEER_3AT",))

    def test_unrenamed_arguments_missing_or_duplicate_defs_are_refused(self):
        self.copy_city()
        original = self.world.read_text(encoding="utf-8")
        for text in (original.replace("--scenario=my_city", "--scenario=moving_cars"),
                     original.replace("DEF DRONE_CITY_TARGET", "DEF WRONG_TARGET"),
                     original + "\nDEF DRONE_CITY_TARGET Solid {}\n",
                     original.replace('controller "eo_scene_supervisor"', '# controller "eo_scene_supervisor"')):
            self.world.write_text(text, encoding="utf-8")
            with self.assertRaises(ValueError):
                validate_world_bindings(self.world, "my_city", ("DRONE_CITY_TARGET",))

    def test_literal_name_repeat_edits_and_refused_overwrite_preserve_work(self):
        with patch.object(scaffold_world, "ROOT", self.root):
            scaffold_world.scaffold("my_example")
            world = self.root / "worlds/my_example.wbt"
            scenario = self.root / "config/scenarios/my_example.yaml"
            self.assertFalse(declares_city_scene(scenario, world))
            for end in (4.0, 2.0):
                data = yaml.safe_load(scenario.read_text(encoding="utf-8"))
                data["air_targets"]["fleet"][0]["motion"].update(
                    start_m=[18., -4., 3.], end_m=[18., end, 3.], speed_m_s=2.)
                scenario.write_text(yaml.safe_dump(data), encoding="utf-8")
                fleet = load_fleet(self.root, "my_example")
                validate_world_bindings(world, "my_example", tuple(m.def_name for m in fleet.members))
                leg = (end + 4) / 2
                self.assertEqual(fleet.members[0].position_at(leg/2), (18., (end-4)/2, 3.))
                before = scenario.read_bytes()
                with self.assertRaises(FileExistsError):
                    scaffold_world.scaffold("my_example")
                self.assertEqual(scenario.read_bytes(), before)


if __name__ == "__main__": unittest.main()
