"""Vendored third-party files match the hashes recorded in their README."""
from __future__ import annotations

import hashlib
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ECHARTS = ROOT / "third_party" / "echarts"


class VendoredEChartsTest(unittest.TestCase):
    def test_files_match_readme_hashes(self):
        readme = (ECHARTS / "README.md").read_text(encoding="utf-8")
        rows = re.findall(r"^\| `([^`]+)` \| `[^`]+` \| `([0-9a-f]{64})` \|$", readme, re.MULTILINE)
        names = {name for name, _ in rows}
        self.assertEqual(names, {"echarts.min.js", "LICENSE", "NOTICE", "LICENSE-d3"})
        for name, expected in rows:
            with self.subTest(file=name):
                digest = hashlib.sha256((ECHARTS / name).read_bytes()).hexdigest()
                self.assertEqual(digest, expected, f"{name} differs from the vendored upstream file; "
                                 "never edit it by hand (third_party/echarts/README.md)")

    def test_readme_names_the_pinned_version(self):
        readme = (ECHARTS / "README.md").read_text(encoding="utf-8")
        self.assertIn("echarts-6.1.0.tgz", readme)
        self.assertRegex(readme, r"sha512-[A-Za-z0-9+/]{86}==")


if __name__ == "__main__":
    unittest.main()
