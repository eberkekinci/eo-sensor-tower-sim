"""Prerequisite failures must be actionable and leave scene/client ports untouched."""
from pathlib import Path
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from eo_runtime.paths import set_project_root
ROOT = Path(__file__).resolve().parents[1]
set_project_root(ROOT)
from eo_runtime import preflight
from eo_cli import run_example, configure
sys.path.insert(0, str(ROOT / "controllers"))
import runtime_deps

class PreflightTests(unittest.TestCase):
    def test_missing_dependency_and_wrong_editable_install_have_repair_commands(self):
        runtime_deps.add_project_venv_site_packages(ROOT)
        with patch.object(runtime_deps.importlib.metadata, "distribution", side_effect=runtime_deps.importlib.metadata.PackageNotFoundError):
            with self.assertRaisesRegex(RuntimeError, "pip install -e"):
                runtime_deps.check_python_dependencies(ROOT)
        with patch.object(runtime_deps.importlib.metadata, "version", return_value="missing"):
            with self.assertRaisesRegex(RuntimeError, "Python dependency.*pip install -e"):
                runtime_deps.check_python_dependencies(ROOT)

    def test_missing_native_build_tools_fail_before_cmake(self):
        with patch.object(preflight.shutil, "which", return_value=None), patch.object(preflight.subprocess, "run") as command:
            with self.assertRaisesRegex(ValueError, "Missing native build prerequisite cmake"):
                preflight.check_build_tools()
            command.assert_not_called()

    def test_occupied_udp_and_tcp_ports_remain_owned_and_partial_probes_close(self):
        for kind in (socket.SOCK_DGRAM, socket.SOCK_STREAM):
            with self.subTest(kind=kind), socket.socket(socket.AF_INET, kind) as owner:
                owner.bind(("127.0.0.1", 0))
                endpoint = owner.getsockname()
                with self.assertRaisesRegex(ValueError, f"{endpoint[1]}.*Preserve its owner"):
                    preflight.require_free_endpoints([("127.0.0.1", 0), endpoint], kind)
                self.assertEqual(owner.getsockname(), endpoint)
            preflight.require_free_endpoints([endpoint], kind)

    def test_missing_or_unloadable_native_library_is_caught_without_startup(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "libeo_net_bridge.so"
            for contents in (None, "not a shared library"):
                if contents: path.write_text(contents)
                with self.assertRaisesRegex(ValueError, "scripts/build.py"):
                    preflight.require_native(path)

    def test_run_missing_assets_and_occupied_command_port_leave_no_outputs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("config", "worlds"):
                shutil.copytree(ROOT / name, root / name, ignore=shutil.ignore_patterns(".*", "*.wbproj"))
            with patch.object(configure, "read_local", return_value={"webots_home":"/unused"}), patch.object(preflight, "check_controller_python"):
                with self.assertRaisesRegex(ValueError, "Generated Mavic.*configure.py"):
                    preflight.check_run(root, "single_drone")
                (root / "protos/generated").mkdir(parents=True)
                (root / "protos/generated/AnimatedMavic.proto").touch()
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as owner:
                    owner.bind(("127.0.0.1", 0))
                    op = json.loads((root / "config/operator.json").read_text())
                    op["port"] = owner.getsockname()[1]
                    (root / "config/operator.json").write_text(json.dumps(op))
                    with patch.object(preflight, "require_world_assets"), patch.object(preflight, "require_native"), self.assertRaisesRegex(ValueError, "Preserve its owner"):
                        preflight.check_run(root, "single_drone")
                    self.assertEqual(owner.getsockname()[1], op["port"])
                self.assertFalse((root / "outputs").exists())

    def test_run_preflight_preserves_both_existing_timing_profile_overrides(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("config", "worlds"):
                shutil.copytree(ROOT / name, root / name, ignore=shutil.ignore_patterns(".*", "*.wbproj"))
            (root / "protos/generated").mkdir(parents=True)
            (root / "protos/generated/AnimatedMavic.proto").touch()
            with patch.object(configure, "read_local", return_value={"webots_home":"/unused"}), \
                    patch.object(preflight, "check_controller_python"), \
                    patch.object(preflight, "require_world_assets"), \
                    patch.object(preflight, "require_native"), patch.object(preflight, "require_free_endpoints"):
                for profile in ("baseline_25fps", "camera_50fps"):
                    with self.subTest(profile=profile):
                        checked = preflight.check_run(root, "single_drone", profile)
                        self.assertEqual(checked["source_world"], root / "worlds/single_drone.wbt")
            self.assertFalse((root / "outputs").exists())

    def test_tracker_missing_extra_and_occupied_receiver_fail_before_output_or_app(self):
        config = ROOT / "example_apps/tracker/config/tracker.yaml"
        with patch.object(preflight.importlib, "import_module", side_effect=ModuleNotFoundError("cv2")):
            with self.assertRaisesRegex(ValueError, "optional tracker.*pip install -e"):
                preflight.check_tracker(ROOT, config)
        with patch.object(preflight, "require_native"), patch.object(preflight.importlib, "import_module") as cv, \
                patch.object(preflight.importlib.metadata, "version", return_value="4.13.0.92"), \
                patch.object(preflight, "require_free_endpoints", side_effect=ValueError("occupied receiver Preserve its owner")):
            with self.assertRaisesRegex(ValueError, "occupied receiver"):
                preflight.check_tracker(ROOT, config)

    def test_missing_sumo_and_stock_city_files_have_actions(self):
        with patch.object(run_example.shutil, "which", return_value=None):
            with self.assertRaisesRegex(ValueError, "apt install sumo sumo-tools"):
                run_example.check_sumo_runtime(Path("/unused"), 8873)
        # Check absent tools/traci without touching the real installation.
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "bin/sumo"
            binary.parent.mkdir(); binary.touch()
            with patch.object(run_example.shutil, "which", return_value=str(binary)):
                with self.assertRaisesRegex(ValueError, "tools/traci"):
                    run_example.check_sumo_runtime(Path(directory), 8873)

    def test_controller_python_preference_is_checked_before_scene(self):
        with tempfile.TemporaryDirectory() as directory:
            pref = Path(directory) / "Cyberbotics/Webots-R2025a.conf"
            pref.parent.mkdir(); pref.write_text("[%General]\npythonCommand=pythonWrong\n")
            with patch.dict(os.environ, {"XDG_CONFIG_HOME":directory}), \
                    patch.object(preflight.subprocess, "run", return_value=subprocess.CompletedProcess([],0,"2.7\n","")) as command:
                with self.assertRaisesRegex(ValueError, "matching Python minor"):
                    preflight.check_controller_python()
                self.assertEqual(command.call_args.args[0][0], "pythonWrong")

    def test_run_launcher_prerequisite_failure_does_not_start_scene_or_create_outputs(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "must_not_exist"
            with patch.object(sys, "argv", ["run_example", "single_drone", "--output", str(output)]), \
                    patch.object(preflight, "check_run", side_effect=ValueError("missing prerequisite")), \
                    patch.object(run_example.subprocess, "Popen") as start:
                with self.assertRaises(SystemExit) as error:
                    run_example.main()
                self.assertEqual(error.exception.code, 2)
                start.assert_not_called()
            self.assertFalse(output.exists())

if __name__ == "__main__": unittest.main()
