"""Compare mode (analyze_tracking.py RUN_A --compare RUN_B): verdict logic and synthetic runs."""
from __future__ import annotations

import io
import json
import shutil
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

from synthetic_tracking_run import build_run, read_report_data, with_faults
from eo_debug.analysis import pipeline
from eo_debug.analysis.compare import judge
from eo_debug.analysis.load import RunRefused

DURATION = 30.0


def summary(**changes):
    base = {"world": "single_drone", "timing_profile": "baseline_25fps", "controller": "eo_tracking.pid:TrackingPid",
            "controller_settings": "config/controllers/pid.json", "oracle": False, "tracked_target": "single_target",
            "settled_rms_px": [0.9, 1.0], "oscillation_hz": None, "top_finding": None}
    base.update(changes)
    return base


class VerdictTests(unittest.TestCase):
    def judge(self, a, b):
        return judge(a, b, settle_band_px=3.0)

    def test_symptom_only_with_your_tracker_is_tracker_side(self):
        result = self.judge(summary(oscillation_hz=1.6, top_finding="tracker.fov_scale"), summary(oracle=True))
        self.assertEqual(result["kind"], "tracker")
        self.assertTrue(result["verdict"].startswith("Oscillation 1.6 Hz in A, none in B (oracle): tracker-side cause."))
        self.assertIn("names tracker.fov_scale", result["verdict"])
        result = self.judge(summary(settled_rms_px=[6.0, 1.0]), summary(oracle=True))
        self.assertIn("6.0 px RMS in A, 1.0 px in B (oracle): tracker-side cause", result["verdict"])

    def test_symptom_with_the_oracle_too_is_tower_side(self):
        result = self.judge(summary(oscillation_hz=1.6), summary(oracle=True, oscillation_hz=1.5))
        self.assertIn("tower-side cause", result["verdict"])
        self.assertIn("(1.6 Hz) and in B (oracle) (1.5 Hz)", result["verdict"])

    def test_controller_swap(self):
        result = self.judge(summary(controller="my.pkg:Mine", oscillation_hz=2.0), summary())
        self.assertEqual(result["kind"], "controller")
        self.assertIn("controller-side cause: A's controller", result["verdict"])
        both = self.judge(summary(controller="my.pkg:Mine", oscillation_hz=2.0), summary(oscillation_hz=2.1))
        self.assertIn("not the controller", both["verdict"])
        settings = self.judge(summary(controller_settings="other.json"), summary())
        self.assertEqual(settings["kind"], "controller")
        mixed = self.judge(summary(controller="my.pkg:Mine"), summary(oracle=True))
        self.assertTrue(any("different trackers" in w for w in mixed["warnings"]))

    def test_no_difference_and_warnings(self):
        result = self.judge(summary(), summary(oracle=True))
        self.assertTrue(result["verdict"].startswith("No difference that matters"))
        self.assertEqual(result["warnings"], [])
        other = self.judge(summary(), summary(world="multi_drone", timing_profile="camera_50fps"))
        self.assertEqual(len(other["warnings"]), 2)
        self.assertIn("world", other["warnings"][0])
        self.assertTrue(self.judge(summary(settled_rms_px=None), summary())["verdict"].startswith("Not comparable"))


class CompareOnSyntheticRuns(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = Path(tempfile.mkdtemp())
        cls.unstable = build_run(cls.tmp / "a", with_faults(duration_s=DURATION, pid={"kp": [26.0, 26.0]},
                                                            gyro_enabled=False))
        cls.oracle = build_run(cls.tmp / "b", with_faults(duration_s=DURATION))
        (cls.oracle / "oracle").mkdir()
        (cls.oracle / "oracle" / "oracle_run.json").write_text(json.dumps({"tool": "oracle_tracker", "faults": {}}),
                                                               encoding="utf-8")
        cls.doc = pipeline.analyse(cls.unstable, compare=cls.oracle)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_comparison_is_written_into_a_only(self):
        c = self.doc["comparison"]
        self.assertEqual(self.doc["schema_version"], 1)
        self.assertEqual((c["kind"], c["b"]["oracle"], c["a"]["oracle"]), ("tracker", True, False))
        self.assertTrue(c["verdict"].startswith("Oscillation "), c["verdict"])
        self.assertIn("none in B (oracle): tracker-side cause", c["verdict"])
        self.assertIsNotNone(c["a"]["oscillation_hz"])
        self.assertIsNone(c["b"]["oscillation_hz"])
        self.assertFalse((self.oracle / "tracking_analysis").exists())
        on_disk = json.loads((self.unstable / "tracking_analysis" / "findings.json").read_text(encoding="utf-8"))
        self.assertEqual(on_disk["comparison"]["verdict"], c["verdict"])
        text = (self.unstable / "tracking_analysis" / "summary.txt").read_text(encoding="utf-8")
        self.assertIn("Comparison (tracker swap)", text)

    def test_report_draws_both_runs(self):
        data = read_report_data(self.unstable / "tracking_analysis" / "report.html")
        spec = data["charts"]["charts"]["compare_true_error"]
        self.assertNotIn("unavailable", spec)
        self.assertEqual((spec["kind"], spec["section"], len(spec["panels"])), ("time", "comparison", 2))
        self.assertEqual([s["name"] for s in spec["panels"][0]["series"]], ["A", "B (oracle)"])
        spectrum = data["charts"]["charts"]["compare_true_error_spectrum"]
        self.assertNotIn("unavailable", spectrum)
        self.assertEqual(len(spectrum["panels"][0]["series"]), 2)
        self.assertIn("comparison", data["findings"])

    def test_without_compare_there_is_no_comparison(self):
        doc = pipeline.analyse(self.oracle, force=True, html=False)
        self.assertNotIn("comparison", doc)
        shutil.rmtree(self.oracle / "tracking_analysis")

    def test_controller_swap_and_refusals(self):
        example = build_run(self.tmp / "example", with_faults(duration_s=DURATION, controller="example"))
        doc = pipeline.analyse(example, compare=self.oracle, html=False)
        self.assertEqual(doc["comparison"]["kind"], "controller")
        self.assertIn("ProportionalController", doc["comparison"]["a"]["controller"])
        with self.assertRaisesRegex(RunRefused, "same run"):
            pipeline.analyse(example, compare=example, force=True, html=False)
        from eo_cli.analyze_tracking import main
        with redirect_stderr(io.StringIO()), redirect_stdout(io.StringIO()), self.assertRaises(SystemExit):
            main([str(example), "--compare-target", "single_target"])
        out = io.StringIO()
        with redirect_stdout(out):
            main([str(example), "--force", "--no-html", "--compare", str(self.oracle)])
        self.assertIn("Comparison (controller swap)", out.getvalue())
        self.assertFalse((self.oracle / "tracking_analysis").exists())


if __name__ == "__main__":
    unittest.main()
