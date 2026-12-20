"""The dual-tower example reproduces its recorded golden (tests/dual_tower_golden.py).

Recorded in configurable-towers session 06; approved by the owner (2026-12-09).
"""
from __future__ import annotations

import json
import unittest

from dual_tower_golden import GOLDEN, snapshot
from test_tower_layout_golden import mismatches


class DualTowerGoldenTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.want = json.loads(GOLDEN.read_text(encoding="utf-8"))
        cls.got = json.loads(json.dumps(snapshot(), allow_nan=False))

    def test_sections_present(self):
        self.assertEqual(sorted(self.got), sorted(self.want))

    def test_each_section_matches(self):
        for section in sorted(self.want):
            with self.subTest(section=section):
                diff = list(mismatches(self.got.get(section), self.want[section], section))
                self.assertEqual(diff[:20], [], f"{len(diff)} differences in {section}")


if __name__ == "__main__":
    unittest.main()
