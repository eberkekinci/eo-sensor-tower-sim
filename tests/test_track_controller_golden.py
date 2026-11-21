"""The default track controller reproduces the pre-refactor PID bit for bit."""
import json
import unittest

from track_controller_golden import GOLDEN, SCENARIOS, run_scenario


class TrackControllerGolden(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = json.loads(GOLDEN.read_text(encoding='utf-8'))

    def test_every_scenario_is_recorded(self):
        self.assertEqual(set(self.golden), set(SCENARIOS))

    def test_steps_match_exactly(self):
        for name in SCENARIOS:
            with self.subTest(scenario=name):
                actual, expected = run_scenario(name), self.golden[name]
                self.assertEqual(len(actual), len(expected))
                for index, (got, want) in enumerate(zip(actual, expected)):
                    if got != want:
                        fields = sorted(k for k in want.keys() | got.keys() if got.get(k) != want.get(k))
                        details = '; '.join(f'{k}: got {got.get(k)!r}, want {want.get(k)!r}'
                                            for k in fields)
                        self.fail(f'{name} step {index} (t={want["t"]}): {details}')


if __name__ == '__main__':
    unittest.main()
