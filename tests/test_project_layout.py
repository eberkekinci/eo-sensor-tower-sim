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
from eo_runtime.host import default_bridge_library_path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

class ProjectLayoutTests(unittest.TestCase):
    def test_grouped_and_legacy_scenarios_use_the_same_loader_and_reject_both(self):
        source = ROOT / "config/scenarios/single_drone.yaml"
        with tempfile.TemporaryDirectory() as temporary:
            # Resolved like scenario_path's result: a Windows TEMP may be an
            # 8.3 short name (C:\\Users\\RUNNER~1\\...) that resolve() expands.
            root = Path(temporary).resolve()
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
            legacy.write_text("preserved customization", encoding="utf-8")
            with patch.object(scaffold_world, "ROOT", root):
                with self.assertRaisesRegex(FileExistsError, "legacy config"):
                    scaffold_world.scaffold("custom")
            self.assertEqual(legacy.read_text(encoding="utf-8"), "preserved customization")
            self.assertFalse((root / "config/scenarios/custom.yaml").exists())

    def test_network_resolves_native_library_against_supplied_checkout(self):
        settings = load_network_config(ROOT).backend_settings
        self.assertEqual(Path(settings["library_path"]), default_bridge_library_path(ROOT))

    def test_scripts_are_python_only_with_no_per_platform_shell_twins(self):
        # One cross-platform implementation per tool: no .sh/.bat/.cmd/.ps1 copies.
        pruned = {"build", "outputs", "graphify-out", "node_modules", "__pycache__"}
        offenders = []
        for directory, names, files in os.walk(ROOT):
            names[:] = [name for name in names if not name.startswith(".") and name not in pruned]
            offenders += [str(Path(directory, name).relative_to(ROOT)) for name in files
                          if Path(name).suffix.lower() in (".sh", ".bat", ".cmd", ".ps1")]
        self.assertEqual(offenders, [], "write scripts in Python that run on Ubuntu and Windows")

    def test_public_commands_work_outside_checkout_without_pythonpath(self):
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV")}
        scripts = [f"scripts/{name}.py" for name in (
            "check_world_assets", "check_scenario_run", "preflight", "configure", "build", "run_example",
            "manual_console", "eo_net_monitor", "eo_net_command_client", "scaffold_world",
            "run_example_tracker", "run_operator_station", "analyze_tracking", "run_oracle_tracker",
            "compute_viewpoint", "generate_timing_profile_world", "build_animated_mavic")]
        scripts += ["tools/release/package_release.py", "tools/validation/probe_moving_cars_control.py",
                    "tools/validation/score_moving_cars_control.py", "tools/validation/score_moving_cars_pacing.py",
                    "tools/validation/validate_tracking_debugger.py"]
        for script in scripts:
            with self.subTest(script=script):
                result = subprocess.run([sys.executable, str(ROOT / script), "--help"],
                                        cwd=tempfile.gettempdir(), env=env, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("usage:", result.stdout)

if __name__ == "__main__":
    unittest.main()
