"""Exercise explicit resource context, scenario compatibility and public entries."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from eo_scenarios.paths import scenario_path
from eo_scenarios.targets import load_fleet
from eo_network.config import load_network_config

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

class ProjectLayoutTests(unittest.TestCase):
    def test_grouped_and_legacy_scenarios_use_the_same_loader_and_reject_both(self):
        source = ROOT / "config/scenarios/single_drone.yaml"
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "config/scenarios").mkdir(parents=True)
            legacy = root / "config/custom.yaml"
            current = root / "config/scenarios/custom.yaml"
            legacy.write_bytes(source.read_bytes())
            original = load_fleet(root, "custom")
            self.assertEqual(scenario_path(root, "custom"), legacy)
            current.write_bytes(source.read_bytes())
            with self.assertRaisesRegex(ValueError, "Ambiguous"):
                scenario_path(root, "custom")
            with self.assertRaisesRegex(ValueError, "Ambiguous"):
                load_fleet(root, "custom")
            legacy.unlink()
            self.assertEqual(load_fleet(root, "custom"), original)
            self.assertEqual(scenario_path(root, "custom"), current)
            current.unlink()
            with self.assertRaisesRegex(ValueError, "Missing scenario"):
                scenario_path(root, "custom")

    def test_scaffold_refuses_to_make_a_grouped_copy_over_a_legacy_customization(self):
        from eo_cli import scaffold_world
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "config").mkdir()
            legacy = root / "config/custom.yaml"
            legacy.write_text("preserved customization")
            with patch.object(scaffold_world, "ROOT", root):
                with self.assertRaisesRegex(FileExistsError, "legacy config"):
                    scaffold_world.scaffold("custom")
            self.assertEqual(legacy.read_text(), "preserved customization")
            self.assertFalse((root / "config/scenarios/custom.yaml").exists())

    def test_network_resolves_native_library_against_supplied_checkout(self):
        settings = load_network_config(ROOT).backend_settings
        self.assertEqual(Path(settings["library_path"]), ROOT / "build/eo_net_bridge/libeo_net_bridge.so")

    def test_public_commands_work_outside_checkout_without_pythonpath(self):
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV")}
        for script in ("check_world_assets", "check_scenario_run", "preflight", "configure", "build", "run_example", "manual_console", "eo_net_monitor",
                       "eo_net_command_client", "scaffold_world", "run_example_tracker",
                       "package_release", "compute_viewpoint", "generate_timing_profile_world",
                       "build_animated_mavic", "probe_moving_cars_control",
                       "score_moving_cars_control", "score_moving_cars_pacing"):
            with self.subTest(script=script):
                result = subprocess.run([sys.executable, str(ROOT / "scripts" / (script + ".py")), "--help"],
                                        cwd="/tmp", env=env, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("usage:", result.stdout)

if __name__ == "__main__":
    unittest.main()
