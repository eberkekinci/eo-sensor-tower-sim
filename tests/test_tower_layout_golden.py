"""The default layout reproduces the single tower recorded before the layout refactor.

See tests/tower_layout_golden.py for what is recorded and how to regenerate it.
The goldens were recorded on Linux (glibc), where the comparison is exact. Other
platforms' maths libraries may round in the last bit, so there floats agree
within FLOAT_TOLERANCE, raw encoded bytes ("hex") are not compared, and their
decoded values are compared instead.
"""
import json
import math
import sys
import unittest

from tower_layout_golden import GOLDEN, snapshot

EXACT = sys.platform.startswith("linux")
FLOAT_TOLERANCE = (1e-12, 1e-9)   # (absolute, relative)


def mismatches(got, want, path=""):
    """Paths where got and want differ (beyond FLOAT_TOLERANCE off Linux)."""
    if not EXACT and type(got) is float and type(want) in (float, int):
        absolute, relative = FLOAT_TOLERANCE
        if not math.isclose(got, want, rel_tol=relative, abs_tol=absolute):
            yield path
    elif isinstance(got, dict) and isinstance(want, dict):
        for key in sorted(got.keys() | want.keys()):
            if not EXACT and key == "hex":
                continue
            if key not in got or key not in want:
                yield f"{path}.{key}"
            else:
                yield from mismatches(got[key], want[key], f"{path}.{key}")
    elif isinstance(got, list) and isinstance(want, list):
        if len(got) != len(want):
            yield f"{path}[len {len(got)} != {len(want)}]"
        else:
            for index, (a, b) in enumerate(zip(got, want)):
                yield from mismatches(a, b, f"{path}[{index}]")
    elif type(got) is not type(want) or got != want:
        yield path


class TowerLayoutGoldenTest(unittest.TestCase):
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
