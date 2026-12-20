"""Official-release identity, installed files and offline setup receipts."""
from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_cli import configure  # noqa: E402
from eo_runtime import host  # noqa: E402
from eo_runtime.build_policy import compatible_run, load_build_policy  # noqa: E402

POLICY = configure.configured_build()
RELEASE = POLICY.release_family


class BuildIdentityTests(unittest.TestCase):
    def test_policy_names_the_official_release(self) -> None:
        self.assertEqual(RELEASE, "R2027a")

    def test_policy_refuses_other_kinds_and_malformed_names(self) -> None:
        for build in ({"policy": "minimum_commit", "channel": "official", "release_family": RELEASE},
                      {"policy": "release", "channel": "nightly", "release_family": RELEASE},
                      {"policy": "release", "channel": "official", "release_family": "2027a"}):
            with self.subTest(build=build), tempfile.TemporaryDirectory() as temporary:
                (Path(temporary) / "config").mkdir()
                (Path(temporary) / "config/simulation.yaml").write_text(
                    yaml.safe_dump({"simulation": {"simulator_build": build}}), encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_build_policy(Path(temporary))

    @staticmethod
    def fake_home(temporary: str, release: str = RELEASE) -> tuple[Path, Path]:
        """A Webots folder with this OS's executable and its resources/version.txt."""
        home = Path(temporary).resolve()
        executable = host.webots_executable(home)
        executable.parent.mkdir(parents=True, exist_ok=True)
        executable.touch()
        (home / "resources").mkdir()
        (home / "resources/version.txt").write_text(release, encoding="utf-8")
        return home, executable

    def verify(self, home: Path, executable: Path, version_text: str) -> dict:
        version = subprocess.CompletedProcess(["webots", "--version"], 0, version_text, "")
        with patch.object(configure.shutil, "which", return_value=str(executable)), \
                patch.object(configure.subprocess, "run", return_value=version):
            return configure.verify_webots(home)

    def test_the_configured_release_is_accepted_without_a_commit(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            home, executable = self.fake_home(temporary)
            actual = self.verify(home, executable, f"Webots version: {RELEASE}")
        self.assertEqual(actual["release_family"], RELEASE)
        self.assertEqual(actual["version"], f"Webots version: {RELEASE}")
        self.assertNotIn("commit", actual)

    def test_another_release_or_a_disagreeing_version_file_is_refused(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            home, executable = self.fake_home(temporary)
            for version_text in ("Webots version: R2025a", "Webots version: R2027b", "Webots"):
                with self.subTest(version=version_text), self.assertRaisesRegex(ValueError, "webots --version"):
                    self.verify(home, executable, version_text)
            (home / "resources/version.txt").write_text("R2025a", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "disagrees with"):
                self.verify(home, executable, f"Webots version: {RELEASE}")

    def test_a_folder_without_the_version_file_is_missing_webots(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            home, executable = self.fake_home(temporary)
            (home / "resources/version.txt").unlink()
            with self.assertRaisesRegex(ValueError, "Missing Webots"):
                self.verify(home, executable, f"Webots version: {RELEASE}")

    @unittest.skipIf(sys.platform == "win32", "Windows launches the verified webots.exe by absolute path, not via PATH")
    def test_system_command_must_resolve_to_the_selected_home(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            home, _executable = self.fake_home(temporary)
            with patch.object(configure.shutil, "which", return_value="/other/webots"), \
                    self.assertRaisesRegex(ValueError, "system webots command"):
                configure.verify_webots(home)

    def test_windows_records_the_verified_executable_by_absolute_path(self) -> None:
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(host, "is_windows", lambda platform=None: True):
            home, executable = self.fake_home(temporary)
            self.assertEqual(executable, home / "msys64/ucrt64/bin/webots.exe")
            executable.with_name("webots-bin.exe").write_bytes(b"binary")
            version = subprocess.CompletedProcess([], 0, f"Webots version: {RELEASE}", "")
            with patch.object(configure.shutil, "which", return_value=None), \
                    patch.object(configure.subprocess, "run", return_value=version) as run:
                actual = configure.verify_webots(home)
        self.assertEqual(run.call_args.args[0], [str(executable), "--version"])
        self.assertEqual(actual["webots_command"], str(executable))
        self.assertEqual(sorted(actual["installation_sha256"]),
                         ["msys64/ucrt64/bin/webots-bin.exe", "msys64/ucrt64/bin/webots.exe"])

    def test_the_check_is_offline_and_a_changed_installation_needs_fresh_setup(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            local = Path(temporary) / "runtime.json"
            actual = {"webots_home": temporary, "release_family": RELEASE,
                      "webots_command": temporary + "/webots", "version": f"Webots version: {RELEASE}",
                      "installation_sha256": {"webots": "same"}}
            with patch.object(configure, "LOCAL", local), \
                    patch.object(configure, "verify_webots", return_value=actual), \
                    patch.object(configure.urllib.request, "urlopen", side_effect=AssertionError("network")):
                local.write_text(json.dumps(actual), encoding="utf-8")
                self.assertEqual(configure.read_local(), actual)
                for saved in ({**actual, "installation_sha256": {"webots": "old"}},
                              {**actual, "release_family": "R2025a"},
                              {key: value for key, value in actual.items() if key != "installation_sha256"}):
                    local.write_text(json.dumps(saved), encoding="utf-8")
                    with self.subTest(saved=saved), self.assertRaisesRegex(ValueError, "changed since setup"):
                        configure.read_local()

    def test_a_recorded_run_is_eligible_only_on_the_configured_release(self) -> None:
        self.assertTrue(compatible_run({"webots_release_family": RELEASE}, POLICY))
        self.assertFalse(compatible_run({"webots_release_family": "R2025a"}, POLICY))
        self.assertFalse(compatible_run({"webots_commit": "0" * 40}, POLICY))


if __name__ == "__main__":
    unittest.main()
