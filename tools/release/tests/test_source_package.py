"""Exercise the public source packager against real temporary Git repositories."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
import sys
sys.path.insert(0, str(ROOT))
from tools.release.package_release import source_paths, write_archive  # noqa: E402


class SourcePackageTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / "source"
        self.root.mkdir()
        subprocess.run(["git", "init", "--quiet", str(self.root)], check=True)
        (self.root / "release_allowlist.txt").write_text("release_allowlist.txt\nREADME.md\n.gitignore\ndocs/\n", encoding="utf-8")
        (self.root / ".gitignore").write_text("outputs/\n.local/\n", encoding="utf-8")
        (self.root / "README.md").write_text("Source package example.\n", encoding="utf-8")
        subprocess.run(["git", "add", "."], cwd=self.root, check=True)

    def test_export_requires_own_git_root_but_normal_archives_do_not(self) -> None:
        nested = self.root / "archive"
        nested.mkdir()
        (nested / "release_allowlist.txt").write_text("README.md\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "own Git checkout"):
            source_paths(nested)
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory)
            (archive / "release_allowlist.txt").write_text("README.md\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Normal archive setup/tests need no Git"):
                source_paths(archive)

    def test_local_world_is_not_implicitly_approved_for_distribution(self) -> None:
        (self.root / "worlds").mkdir()
        (self.root / "worlds/my_example.wbt").write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "outside release_allowlist.*worlds/my_example.wbt"):
            source_paths(self.root)

    def test_named_world_review_includes_dependencies_but_not_a_second_world(self) -> None:
        for name, text in {
            "worlds/my_example.wbt": "#VRML_SIM R2025a utf8\n",
            "config/scenarios/my_example.yaml": "reviewed deterministic scenario\n",
            "tests/test_my_example.py": "# reviewed scenario test\n",
            "docs/my_example_provenance.md": "Reviewed project/stock asset provenance.\n",
        }.items():
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")
        allowlist = self.root / "release_allowlist.txt"
        with self.assertRaisesRegex(ValueError, "outside release_allowlist"):
            source_paths(self.root)
        allowlist.write_text(allowlist.read_text(encoding="utf-8") +
            "worlds/my_example.wbt\nconfig/\ntests/\n", encoding="utf-8")
        archive = Path(self.temporary.name) / "contribution.tar.gz"
        report = write_archive(self.root, archive)
        names = {entry["path"] for entry in report["files"]}
        self.assertTrue({"worlds/my_example.wbt", "config/scenarios/my_example.yaml",
                         "tests/test_my_example.py", "docs/my_example_provenance.md"} <= names)
        (self.root / "worlds/unreviewed.wbt").write_text("# unreviewed\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "outside release_allowlist.*unreviewed.wbt"):
            source_paths(self.root)

    def test_includes_new_source_but_omits_ignored_local_files(self) -> None:
        (self.root / "docs").mkdir()
        (self.root / "docs/guide.md").write_text("New guide\n", encoding="utf-8")
        (self.root / ".local").mkdir()
        (self.root / ".local/machine.json").write_text("{}", encoding="utf-8")
        self.assertIn(self.root / "docs/guide.md", source_paths(self.root))
        self.assertNotIn(self.root / ".local/machine.json", source_paths(self.root))

    def test_rejects_unreviewed_source_and_generated_files(self) -> None:
        for name in ("unreviewed.py", "docs/capture.log", "docs/moving_cars_milestone5.md"):
            with self.subTest(name=name):
                path = self.root / name
                path.parent.mkdir(exist_ok=True)
                path.write_text("must not ship\n", encoding="utf-8")
                with self.assertRaises(ValueError):
                    source_paths(self.root)
                path.unlink()

    def test_rejects_symlinks_in_allowed_source_paths(self) -> None:
        (self.root / "docs").mkdir()
        try:
            (self.root / "docs/linked.md").symlink_to(self.root / "README.md")
        except OSError as error:  # Windows without Developer Mode/privilege
            self.skipTest(f"cannot create a symlink here: {error}")
        with self.assertRaisesRegex(ValueError, "regular file"):
            source_paths(self.root)

    def test_deliberately_deleted_tracked_file_is_omitted(self) -> None:
        (self.root / "README.md").unlink()
        self.assertNotIn(self.root / "README.md", source_paths(self.root))

    def test_archive_is_reproducible_and_inventory_matches_extracted_bytes(self) -> None:
        first = Path(self.temporary.name) / "first.tar.gz"
        second = Path(self.temporary.name) / "second.tar.gz"
        report = write_archive(self.root, first)
        write_archive(self.root, second)
        self.assertEqual(first.read_bytes(), second.read_bytes())
        self.assertEqual(report["archive_sha256"], hashlib.sha256(first.read_bytes()).hexdigest())
        self.assertEqual(json.loads(first.with_suffix(".gz.json").read_text(encoding="utf-8")), report)
        with tarfile.open(first) as archive:
            for member, entry in zip(archive.getmembers(), report["files"], strict=True):
                self.assertEqual(member.name, "eo-sensor-tower-sim/" + entry["path"])
                self.assertEqual(member.mtime, 0)
                self.assertEqual(member.uid, 0)
                self.assertEqual(hashlib.sha256(archive.extractfile(member).read()).hexdigest(), entry["sha256"])

    def test_refuses_to_overwrite_existing_output(self) -> None:
        path = Path(self.temporary.name) / "source.tar.gz"
        write_archive(self.root, path)
        original = path.read_bytes()
        with self.assertRaises(FileExistsError):
            write_archive(self.root, path)
        self.assertEqual(path.read_bytes(), original)

    def test_refuses_unsafe_allowlist_or_archive_prefix(self) -> None:
        with self.assertRaises(ValueError):
            write_archive(self.root, Path(self.temporary.name) / "unsafe.tar.gz", "../escape")
        (self.root / "release_allowlist.txt").write_text("../outside/\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Unsafe allowlist"):
            source_paths(self.root)


if __name__ == "__main__":
    unittest.main()
