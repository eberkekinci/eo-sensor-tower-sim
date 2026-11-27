"""Validation matrix scoring (tools/validation/validate_tracking_debugger.py), offline."""
from __future__ import annotations

import importlib.util
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("validate_tracking_debugger",
                                               ROOT / "tools/validation/validate_tracking_debugger.py")
matrix = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = matrix          # dataclasses resolve their module while it executes
_spec.loader.exec_module(matrix)

from oracle_tracker.faults import EXPECTED_FINDING  # noqa: E402
from eo_debug.analysis.findings import ALL_IDS  # noqa: E402


def document(findings=(), *, settled=(0.4, 0.6), coverage=1.0, tracked="single_target"):
    return {"run": {"tracked_target": tracked},
            "findings": [{"id": i, "link": i.split(".")[0]} for i in findings],
            "verdict": {"sentence": "x"},
            "metrics": {"outcome": {"rms_x_px": 5.0, "rms_y_px": 4.0,
                                    "settled_rms_px": {"x": settled[0], "y": settled[1]},
                                    "steady_offset_px": {"x": 0.1, "y": -0.2}},
                        "input_health": {"measurement_coverage": coverage}},
            "skipped_checks": []}


class ScoringTests(unittest.TestCase):
    def setUp(self):
        self.cases = {c.name: c for c in matrix.cases()}

    def test_every_case_expects_a_real_finding_id_matching_its_fault(self):
        for case in self.cases.values():
            with self.subTest(case=case.name):
                if case.expected is not None:
                    self.assertIn(case.expected, ALL_IDS)
                for fault in case.faults:
                    self.assertEqual(EXPECTED_FINDING[fault.partition("=")[0]], case.expected)

    def test_baseline_needs_no_tracker_finding_and_a_small_settled_error(self):
        baseline = self.cases["baseline"]
        self.assertTrue(matrix.score(baseline, document(["outcome.slow_settling"]))["passed"])
        self.assertFalse(matrix.score(baseline, document(["tracker.bias"]))["passed"])
        self.assertFalse(matrix.score(baseline, document(settled=(0.5, 3.5)))["passed"])
        self.assertFalse(matrix.score(baseline, document(tracked=None))["passed"])

    def test_fault_needs_its_id_as_the_top_tracker_finding(self):
        fov = self.cases["fov_deg"]
        # Findings arrive ranked: other links before it do not matter, other tracker ids do.
        ok = matrix.score(fov, document(["outcome.oscillation", "tracker.fov_scale", "tracker.lag"]))
        self.assertTrue(ok["passed"])
        self.assertEqual(ok["top_tracker_finding"], "tracker.fov_scale")
        self.assertFalse(matrix.score(fov, document(["tracker.lag", "tracker.fov_scale"]))["passed"])
        self.assertFalse(matrix.score(fov, document([]))["passed"])

    def test_drop_case_checks_coverage(self):
        drop = self.cases["drop_fraction"]
        self.assertTrue(matrix.score(drop, document([], coverage=0.68))["passed"])
        self.assertFalse(matrix.score(drop, document([], coverage=0.9))["passed"])
        self.assertFalse(matrix.score(drop, document(["tracker.refusals"], coverage=0.7))["passed"])

    def test_markdown_lists_every_case(self):
        results = [matrix.score(self.cases["baseline"], document()),
                   matrix.score(self.cases["fov_deg"], document(["tracker.lag"]))]
        text = matrix.markdown(results, 600.0)
        self.assertIn("| baseline |", text)
        self.assertIn("1 of 2 cases passed.", text)


if __name__ == "__main__":
    unittest.main()
