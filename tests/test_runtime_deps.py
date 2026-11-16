from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
sys.path.insert(0, str(ROOT / "controllers"))

from runtime_deps import add_project_venv_site_packages


class RuntimeDependencyTests(unittest.TestCase):
    def test_absent_venv_reports_required_install(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            with self.assertRaisesRegex(RuntimeError, "compatible project .venv"):
                add_project_venv_site_packages(Path(temporary))

    def test_incompatible_venv_is_refused_before_loading_dependencies(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / ".venv").mkdir()
            (root / ".venv/pyvenv.cfg").write_text("version = 2.7.18\n", encoding="utf-8")
            with self.assertRaisesRegex(RuntimeError, "compatible project .venv"):
                add_project_venv_site_packages(root)

    def test_project_venv_makes_pyyaml_importable(self) -> None:
        add_project_venv_site_packages(ROOT)
        import yaml
        self.assertTrue(hasattr(yaml, "safe_load"))


if __name__ == "__main__":
    unittest.main()
