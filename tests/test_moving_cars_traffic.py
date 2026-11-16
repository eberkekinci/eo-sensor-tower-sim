"""Fixed SUMO model pool and launch configuration for the city example."""
from __future__ import annotations

from pathlib import Path
import re
import socket
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_scenarios.targets import load_fleet  # noqa: E402
from eo_runtime.world_generation import generate_world  # noqa: E402
from eo_cli.run_example import apply_traffic_settings, load_traffic_settings, wait_for_traffic_port  # noqa: E402


class MovingCarsTrafficTests(unittest.TestCase):
    def test_fixed_pool_covers_five_distinct_stock_models(self) -> None:
        world = (ROOT / "worlds/moving_cars.wbt").read_text(encoding="utf-8")
        slots = re.findall(
            r"(?s)DEF SUMO_VEHICLE(\d+) Solid \{.*?children \[\s*(\w+) \{", world)
        self.assertEqual([int(index) for index, _ in slots], list(range(30)))
        self.assertEqual(
            [model for _, model in slots[:5]],
            ["BmwX5Simple", "TeslaModel3Simple", "ToyotaPriusSimple",
             "MercedesBenzSprinterSimple", "RangeRoverSportSVRSimple"],
        )
        self.assertEqual(world.count("SumoInterface {"), 1)
        self.assertIn('networkFiles "WEBOTS_HOME/projects/vehicles/worlds/city_net"', world)
        self.assertEqual(len(load_fleet(ROOT, "moving_cars").members), 1)

    def test_configuration_changes_only_temporary_sumo_fields(self) -> None:
        settings = load_traffic_settings(
            ROOT / "config/scenarios/moving_cars.yaml", ROOT / "worlds/moving_cars.wbt", 8)
        self.assertEqual(settings, {
            "seed": 12345, "step_ms": 200, "max_vehicles": 10, "traci_port": 8873})
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "traffic.wbt"
            generate_world(ROOT / "worlds/moving_cars.wbt", output, "baseline_25fps")
            original = output.read_text(encoding="utf-8")
            revised = dict(settings, seed=7, step_ms=40, max_vehicles=5, traci_port=8874)
            apply_traffic_settings(output, revised)
            changed = output.read_text(encoding="utf-8")
            expected = original
            for old, new in (("seed 12345", "seed 7"), ("step 200", "step 40"),
                             ("maxVehicles 10", "maxVehicles 5"), ("port 8873", "port 8874")):
                self.assertEqual(expected.count(old), 1)
                expected = expected.replace(old, new, 1)
            self.assertEqual(changed, expected)
            self.assertEqual(changed.count("DEF SUMO_VEHICLE"), 30)
            self.assertEqual((ROOT / "worlds/moving_cars.wbt").read_text(encoding="utf-8").count("seed 12345"), 1)

    def test_traffic_port_wait_detects_live_listener(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server:
            server.bind(("127.0.0.1", 0))
            server.listen()
            port = server.getsockname()[1]
            self.assertFalse(wait_for_traffic_port(port, timeout_s=0.01))
        self.assertTrue(wait_for_traffic_port(port, timeout_s=0.01))

    def test_non_grid_sumo_step_is_refused(self) -> None:
        original = (ROOT / "config/scenarios/moving_cars.yaml").read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as directory:
            scenario = Path(directory) / "moving_cars.yaml"
            scenario.write_text(original.replace("step_ms: 200", "step_ms: 201"), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "multiple"):
                load_traffic_settings(scenario, ROOT / "worlds/moving_cars.wbt", 8)


if __name__ == "__main__":
    unittest.main()
