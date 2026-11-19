"""Minimum-commit compatibility, installed identity and offline setup receipts."""
from __future__ import annotations

import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import urllib.error

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_cli import configure  # noqa: E402
from eo_runtime import host  # noqa: E402
from eo_runtime.build_policy import BuildPolicy, ancestry_receipt, compatible_run  # noqa: E402

POLICY = configure.configured_build()
MINIMUM = POLICY.minimum_commit
LATER = "f51cb7e4a624a5950289931ae917580488bdeac7"


class BuildIdentityTests(unittest.TestCase):
    def test_policy_has_a_floor_and_separate_validated_reference(self) -> None:
        self.assertEqual(POLICY.release_family, "R2025a")
        self.assertEqual(len(MINIMUM), 40)
        self.assertEqual(len(POLICY.validated_commit), 40)

    @staticmethod
    def fake_home(temporary: str, commit: str = MINIMUM) -> tuple[Path, Path]:
        """A Webots folder with this OS's executable and the commit identity."""
        home = Path(temporary).resolve()
        executable = host.webots_executable(home)
        executable.parent.mkdir(parents=True, exist_ok=True)
        executable.touch()
        (home / "resources").mkdir()
        (home / "resources/commit.txt").write_text(commit + "\n", encoding="utf-8")
        return home, executable

    def test_installed_identity_is_actual_commit_not_the_minimum(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            home, executable = self.fake_home(temporary)
            for commit, version_text in ((MINIMUM, f"Webots version: R2025a Nightly Build 29/9/2026 {MINIMUM}"),
                                         (LATER, f"Webots version: R2025a Nightly Build 10/11/2026 {LATER}"),
                                         (LATER, "Webots version: R2025a")):
                with self.subTest(version=version_text):
                    (home / "resources/commit.txt").write_text(commit + "\n", encoding="utf-8")
                    version = subprocess.CompletedProcess(["webots", "--version"], 0, version_text, "")
                    with patch.object(configure.shutil, "which", return_value=str(executable)), \
                            patch.object(configure.subprocess, "run", return_value=version):
                        actual = configure.verify_webots(home)
                    self.assertEqual(actual["commit"], commit)
                    self.assertEqual(actual["release_family"], "R2025a")

    def test_wrong_family_or_commit_is_refused(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            home, executable = self.fake_home(temporary)
            for version_text in (f"Webots version: R2025a Nightly Build 10/11/2026 {LATER}",
                                 f"Webots version: R2025b Nightly Build 10/11/2026 {MINIMUM}"):
                with patch.object(configure.shutil, "which", return_value=str(executable)), \
                        patch.object(configure.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, version_text, "")), \
                        self.assertRaisesRegex(ValueError, "webots --version"):
                    configure.verify_webots(home)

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
            version = subprocess.CompletedProcess([], 0, f"Webots version: R2025a Nightly Build 29/9/2026 {MINIMUM}", "")
            with patch.object(configure.shutil, "which", return_value=None), \
                    patch.object(configure.subprocess, "run", return_value=version) as run:
                actual = configure.verify_webots(home)
        self.assertEqual(run.call_args.args[0], [str(executable), "--version"])
        self.assertEqual(actual["webots_command"], str(executable))
        self.assertEqual(sorted(actual["installation_sha256"]),
                         ["msys64/ucrt64/bin/webots-bin.exe", "msys64/ucrt64/bin/webots.exe"])

    def test_minimum_is_accepted_without_network_or_git(self) -> None:
        with patch.object(configure.urllib.request, "urlopen", side_effect=AssertionError("network")):
            proof = configure.verify_ancestry(MINIMUM, POLICY)
        self.assertEqual(proof["status"], "identical")
        self.assertEqual(proof["method"], "identity")

    def test_upstream_descendant_is_accepted_and_receipt_records_both_commits(self) -> None:
        payload = {"status": "ahead", "base_commit": {"sha": MINIMUM},
                   "merge_base_commit": {"sha": MINIMUM}}
        with patch.object(configure.urllib.request, "urlopen", return_value=io.BytesIO(json.dumps(payload).encode())) as request:
            receipt = configure.verify_ancestry(LATER, POLICY)
        self.assertIn(MINIMUM + "..." + LATER, request.call_args.args[0].full_url)
        self.assertEqual(receipt["commit"], LATER)
        self.assertEqual(receipt["minimum_commit"], MINIMUM)
        self.assertEqual(receipt["status"], "ahead")

    def test_earlier_diverged_or_malformed_upstream_comparisons_are_refused(self) -> None:
        for payload in ({"status": "behind"}, {"status": "diverged"}, [],
                        {"status": "ahead", "base_commit": None},
                        {"status": "ahead", "base_commit": {"sha": MINIMUM}, "merge_base_commit": {"sha": "0"*40}}):
            with self.subTest(payload=payload), \
                    patch.object(configure.urllib.request, "urlopen", return_value=io.BytesIO(json.dumps(payload).encode())), \
                    self.assertRaises(ValueError):
                configure.verify_ancestry(LATER, POLICY)
        with patch.object(configure.urllib.request, "urlopen", side_effect=urllib.error.URLError("offline")), \
                self.assertRaisesRegex(ValueError, "--webots-source"):
            configure.verify_ancestry(LATER, POLICY)

    def test_cached_future_build_checks_offline_and_changed_installation_is_refused(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            local = Path(temporary) / "runtime.json"
            actual = {"webots_home": temporary, "commit": LATER, "release_family": "R2025a",
                      "webots_command": temporary + "/webots", "version": "Webots version: R2025a"}
            local.write_text(json.dumps({**actual, "compatibility": ancestry_receipt(POLICY, LATER, "github_compare")}), encoding="utf-8")
            with patch.object(configure, "LOCAL", local), \
                    patch.object(configure, "verify_webots", return_value=actual), \
                    patch.object(configure.urllib.request, "urlopen", side_effect=AssertionError("network")):
                self.assertEqual(configure.read_local()["commit"], LATER)
                local.write_text(json.dumps({**actual, "commit": MINIMUM}), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "changed since setup"):
                    configure.read_local()
                local.write_text(json.dumps(actual), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "missing or stale"):
                    configure.read_local()

    def test_changed_installation_files_require_fresh_setup_even_at_same_commit(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            local = Path(directory) / "runtime.json"
            actual = {"webots_home":directory, "commit":MINIMUM, "release_family":"R2025a",
                      "installation_sha256":{"webots":"new"}}
            local.write_text(json.dumps({**actual,"installation_sha256":{"webots":"old"}}), encoding="utf-8")
            with patch.object(configure, "LOCAL", local), patch.object(configure, "verify_webots", return_value=actual):
                with self.assertRaisesRegex(ValueError, "files changed.*fingerprints"):
                    configure.read_local()

    def test_historical_minimum_record_remains_readable_but_later_record_needs_matching_proof(self) -> None:
        self.assertTrue(compatible_run({"webots_commit": MINIMUM}, POLICY))
        identity = {"webots_commit": LATER, "webots_release_family": "R2025a",
                    "webots_compatibility": ancestry_receipt(POLICY, LATER, "local_git")}
        self.assertTrue(compatible_run(identity, POLICY))
        self.assertFalse(compatible_run({"webots_commit": LATER}, POLICY))
        self.assertFalse(compatible_run({**identity, "webots_release_family": "R2025b"}, POLICY))
        identity["webots_compatibility"]["minimum_commit"] = "0"*40
        self.assertFalse(compatible_run(identity, POLICY))

    def test_real_local_git_checks_ancestry_instead_of_dates_or_hash_order(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            repo = Path(temporary)
            def git(*args):
                return subprocess.check_output(["git", "-c", "user.name=Build Test", "-c", "user.email=build-test@localhost", *args], cwd=repo, text=True).strip()
            git("init", "--quiet")
            path = repo / "identity"
            def commit(text):
                path.write_text(text, encoding="utf-8")
                git("add", "identity")
                git("commit", "--quiet", "-m", text)
                return git("rev-parse", "HEAD")
            old = commit("before minimum")
            minimum = commit("minimum")
            later = commit("descendant")
            policy = BuildPolicy("R2025a", minimum, minimum, POLICY.repository)
            self.assertEqual(configure.verify_ancestry(later, policy, repo)["status"], "ahead")
            with self.assertRaises(ValueError):
                configure.verify_ancestry(old, policy, repo)
            git("checkout", "--quiet", "-b", "diverged", old)
            unrelated = commit("other branch")
            with self.assertRaises(ValueError):
                configure.verify_ancestry(unrelated, policy, repo)


if __name__ == "__main__":
    unittest.main()
