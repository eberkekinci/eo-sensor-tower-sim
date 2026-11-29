"""Ordinary checks must work without Git and after creating a local world."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from world_fixtures import BUILTIN_WORLD_NAMES
from eo_runtime.paths import set_project_root
ROOT = Path(__file__).resolve().parents[1]
set_project_root(ROOT)
from eo_cli import scaffold_world

class ValidationBoundaryTests(unittest.TestCase):
    def test_git_free_source_checks_before_and_after_scaffolding_ordinary_name(self):
        # A filesystem source copy outside any ancestor Git tree; no exporter/install shortcuts.
        with tempfile.TemporaryDirectory(prefix="eo-normal-source-") as directory:
            root = Path(directory) / "source"
            root.mkdir()
            for name in ("docs", "scripts", "templates", "example_apps", "examples"):
                shutil.copytree(ROOT / name, root / name,
                                ignore=shutil.ignore_patterns("__pycache__", ".*", "*.wbproj"))
            (root / "worlds").mkdir()
            for name in BUILTIN_WORLD_NAMES:
                shutil.copy2(ROOT / "worlds" / name, root / "worlds" / name)
            for name in ("README.md", "CONTRIBUTING.md", "AGENTS.md", "CLAUDE.md", "LICENSE", "NOTICE", "CITATION.cff", "requirements.txt", "release_allowlist.txt", "pyproject.toml", "CHANGELOG.md"):
                shutil.copy2(ROOT / name, root / name)
            # Public guides link to the native usage document; keep this source
            # fixture complete enough to exercise those links without Git.
            (root / "external/udp_rtp").mkdir(parents=True)
            shutil.copy2(ROOT / "external/udp_rtp/USAGE.md", root / "external/udp_rtp/USAGE.md")
            (root / "third_party/echarts").mkdir(parents=True)   # the tracking report docs link here
            shutil.copy2(ROOT / "third_party/echarts/README.md", root / "third_party/echarts/README.md")
            (root / "tools/release").mkdir(parents=True)   # the source exporter is a required public file
            shutil.copy2(ROOT / "tools/release/package_release.py", root / "tools/release/package_release.py")
            (root / "tests").mkdir()
            shutil.copy2(ROOT / "tests/test_release_package.py", root / "tests/test_release_package.py")
            for scaffold in (False, True):
                if scaffold:
                    with patch.object(scaffold_world, "ROOT", root): scaffold_world.scaffold("my_example")
                    self.assertTrue((root / "worlds/my_example.wbt").is_file())
                    self.assertTrue((root / "config/scenarios/my_example.yaml").is_file())
                result = subprocess.run([sys.executable, "-m", "unittest", "discover", "-s", "tests", "-v"],
                                        cwd=root, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertFalse((root / ".git").exists())

if __name__ == "__main__": unittest.main()
