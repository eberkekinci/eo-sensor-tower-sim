"""The default track controller reproduces the pre-refactor PID.

The goldens were recorded on Linux (glibc). There the comparison is exact: bit for
bit. Other platforms' C maths libraries may round sin, cos, tan, atan and atan2
differently in the last bit, so there floats must agree within FLOAT_TOLERANCE
and everything else (ints, bools, strings, nulls, structure) exactly.
"""
import json
import math
import sys
import unittest

from track_controller_golden import GOLDEN, SCENARIOS, run_scenario

EXACT = sys.platform.startswith('linux')
# (absolute, relative). Injected 1-ULP libm errors drift below 3e-14 absolute.
FLOAT_TOLERANCE = (1e-12, 1e-9)


def expand(records):
    """Steps with the stats/status diffs replaced by the full dicts at that step."""
    stats, status = {}, {}
    for record in records:
        stats, status = {**stats, **record['stats']}, {**status, **record['status']}
        yield {**record, 'stats': stats, 'status': status}


def mismatches(got, want, path=''):
    """Paths where got and want differ beyond FLOAT_TOLERANCE (floats) or at all."""
    if type(got) is float and type(want) is float:
        absolute, relative = FLOAT_TOLERANCE
        if not math.isclose(got, want, rel_tol=relative, abs_tol=absolute):
            yield path
    elif isinstance(got, dict) and isinstance(want, dict):
        for key in sorted(got.keys() | want.keys()):
            if key not in got or key not in want:
                yield f'{path}.{key}'
            else:
                yield from mismatches(got[key], want[key], f'{path}.{key}')
    elif isinstance(got, list) and isinstance(want, list) and len(got) == len(want):
        for index, (a, b) in enumerate(zip(got, want)):
            yield from mismatches(a, b, f'{path}[{index}]')
    elif type(got) is not type(want) or got != want:
        yield path


class TrackControllerGolden(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = json.loads(GOLDEN.read_text(encoding='utf-8'))

    def test_every_scenario_is_recorded(self):
        self.assertEqual(set(self.golden), set(SCENARIOS))

    def test_steps_match(self):
        for name in SCENARIOS:
            with self.subTest(scenario=name):
                actual, expected = run_scenario(name), self.golden[name]
                self.assertEqual(len(actual), len(expected))
                if EXACT:
                    pairs = zip(actual, expected)
                else:
                    pairs = zip(expand(actual), expand(expected))
                for index, (got, want) in enumerate(pairs):
                    if EXACT and got == want:
                        continue
                    fields = (sorted(k for k in want.keys() | got.keys() if got.get(k) != want.get(k))
                              if EXACT else sorted({p.split('.')[1].split('[')[0]
                                                    for p in mismatches(got, want)}))
                    if fields:
                        details = '; '.join(f'{k}: got {got.get(k)!r}, want {want.get(k)!r}'
                                            for k in fields)
                        self.fail(f'{name} step {index} (t={want["t"]}): {details}')


if __name__ == '__main__':
    unittest.main()
