from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
sys.path.insert(0, str(ROOT / "controllers"))

from runtime_deps import add_project_venv_site_packages, check_python_dependencies, file_url_path


class RuntimeDependencyTests(unittest.TestCase):
    def test_editable_install_of_this_checkout_is_accepted(self) -> None:
        # Same order as bootstrap_project: the venv's dist-info must outrank the
        # setuptools egg-info that `pip install -e .` leaves in the source root.
        add_project_venv_site_packages(ROOT)
        check_python_dependencies(ROOT)

    def test_file_url_round_trips_this_checkout(self) -> None:
        # pip records the editable source as a file URL: file:///D:/a/... on Windows.
        self.assertEqual(file_url_path(ROOT.as_uri()), ROOT)

    @unittest.skipUnless(sys.platform == "win32", "drive letters exist only on Windows")
    def test_windows_drive_letter_url(self) -> None:
        self.assertEqual(file_url_path("file:///D:/a/eo%20sim"), Path(r"D:\a\eo sim"))

    def test_non_file_url_is_refused(self) -> None:
        for url in ("", "https://example.invalid/eo"):
            with self.assertRaises(ValueError):
                file_url_path(url)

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
