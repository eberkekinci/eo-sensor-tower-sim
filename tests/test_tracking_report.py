"""report.html: structure, embedded data, self-containment, size and decimation.

The report runs on synthetic closed-loop runs (tests/synthetic_tracking_run.py),
including a 60 s run with the FOV fault for the size bound (a real 60 s run has
7500 steps and about 1250 measurements; the synthetic one has 7500 and 1500).
"""
from __future__ import annotations

import io
import json
import re
import shutil
import tempfile
import unittest
from contextlib import redirect_stdout
from html.parser import HTMLParser
from pathlib import Path
from unittest import mock

import numpy as np

from synthetic_tracking_run import build_run, read_report_data, with_faults
from eo_debug.analysis import charts, pipeline, report
from eo_debug.analysis.decimate import decimate
from eo_debug.analysis.findings import CHART_IDS, CHARTS, Finding

SIZE_LIMIT_BYTES = 5_000_000


class _Collector(HTMLParser):
    """Collects tags, attributes and script/style text; records nesting errors."""

    VOID = {"meta", "link", "br", "img", "input", "hr", "area", "base", "col", "source", "wbr"}

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.stack, self.errors, self.tags, self.attrs = [], [], [], []
        self.text: dict[str, list[str]] = {"script": [], "style": []}

    def handle_starttag(self, tag, attrs):
        self.tags.append(tag)
        self.attrs.append((tag, dict(attrs)))
        if tag not in self.VOID:
            self.stack.append(tag)

    def handle_endtag(self, tag):
        if not self.stack or self.stack[-1] != tag:
            self.errors.append(f"unexpected </{tag}> (open: {self.stack[-3:]})")
            return
        self.stack.pop()

    def handle_data(self, data):
        if self.stack and self.stack[-1] in self.text:
            self.text[self.stack[-1]].append(data)


def _parse(path: Path) -> _Collector:
    parser = _Collector()
    parser.feed(path.read_text(encoding="utf-8"))
    parser.close()
    return parser


class ReportOnSyntheticRuns(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = Path(tempfile.mkdtemp())
        cls.fov_run = build_run(cls.tmp/"fov60", with_faults(duration_s=60, fov_used_deg=52))
        cls.fov_doc = pipeline.analyse(cls.fov_run)
        cls.fov_report = cls.fov_run/"tracking_analysis"/"report.html"

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_the_html_parses_with_balanced_elements(self):
        parser = _parse(self.fov_report)
        self.assertEqual(parser.errors, [])
        self.assertEqual(parser.stack, [])
        self.assertEqual(parser.tags[0], "html")
        ids = [a.get("id") for _, a in parser.attrs]
        for required in ("app", "report-data", "timebar-chart", "zoom-reset"):
            self.assertIn(required, ids)

    def test_embedded_data_holds_every_finding_and_every_chart(self):
        data = read_report_data(self.fov_report)
        on_disk = json.loads((self.fov_run/"tracking_analysis"/"findings.json").read_text(encoding="utf-8"))
        self.assertEqual(data["findings"], on_disk)
        self.assertEqual([f["id"] for f in data["findings"]["findings"]], ["tracker.fov_scale"])
        specs = data["charts"]["charts"]
        self.assertEqual(list(specs), list(CHART_IDS))
        self.assertEqual(len(CHART_IDS), 24)
        for chart_id, spec in specs.items():
            with self.subTest(chart=chart_id):
                self.assertEqual(spec["id"], chart_id)
                self.assertIn(spec["section"], CHARTS)
                self.assertNotIn("could not be drawn", spec.get("unavailable") or "")
        for finding in data["findings"]["findings"]:
            for chart_id in finding["charts"]:
                self.assertNotIn("unavailable", specs[chart_id])
        # Only the refusals timeline lacks data in this run (it has no refusals).
        # Comparison charts are drawn only with --compare RUN_B.
        self.assertEqual([c for c, s in specs.items() if "unavailable" in s],
                         ["refusals_timeline", "compare_true_error", "compare_true_error_spectrum"])

    def test_charts_show_the_fault(self):
        specs = read_report_data(self.fov_report)["charts"]["charts"]
        geometry = specs["tracker_geometry_x"]
        self.assertIn("implied FOV 52.0", geometry["note"])
        fit = next(s for s in geometry["panels"][0]["series"] if s["name"] == "fit")
        slope = (fit["y"][1] - fit["y"][0]) / (fit["x"][1] - fit["x"][0])
        self.assertAlmostEqual(slope, 0.697, delta=0.01)
        self.assertEqual(specs["true_error_timeseries"]["kind"], "time")
        self.assertTrue(specs["true_error_timeseries"]["areas"], "TRACKER bands")
        self.assertEqual(len(specs["loop_bode"]["panels"]), 2)

    def test_no_external_references(self):
        parser = _parse(self.fov_report)
        for tag, attrs in parser.attrs:
            for name in ("src", "href", "srcset", "data", "action", "poster"):
                self.assertNotIn(name, attrs, f"<{tag} {name}=...> references another file")
        self.assertNotIn("link", parser.tags)
        self.assertNotIn("iframe", parser.tags)
        css = "".join(parser.text["style"])
        self.assertNotRegex(css, r"url\(|@import")
        text = self.fov_report.read_text(encoding="utf-8")
        self.assertNotRegex(text, r"""(src|href)\s*=\s*["']?(https?:)?//""")
        self.assertNotIn("fonts.googleapis", text)

    def test_the_vendored_echarts_is_inlined_unchanged(self):
        scripts = _parse(self.fov_report).text["script"]
        echarts = report.echarts_path().read_text(encoding="utf-8")
        self.assertIn(report.embed_script(echarts), scripts)

    def test_a_60_s_run_stays_under_the_size_target_at_full_resolution(self):
        size = self.fov_report.stat().st_size
        self.assertLess(size, SIZE_LIMIT_BYTES, f"{size} bytes")
        data = read_report_data(self.fov_report)
        self.assertEqual(data["charts"]["decimated"], [])
        self.assertEqual(len(data["charts"]["time_bases"]["steps"]), 7500)

    def test_long_series_are_thinned_and_the_page_says_so(self):
        with mock.patch.object(charts, "POINT_CAP", 2000):
            pipeline.analyse(self.fov_run, force=True)
        try:
            data = read_report_data(self.fov_report)
            self.assertIn("true_error_timeseries", data["charts"]["decimated"])
            series = data["charts"]["charts"]["true_error_timeseries"]["panels"][0]["series"][0]
            self.assertIsInstance(series["x"], list)
            self.assertLessEqual(sum(v is not None for v in series["y"]), 2000 + 8)
        finally:
            pipeline.analyse(self.fov_run, force=True)

    def test_no_html_writes_no_report(self):
        from eo_cli.analyze_tracking import main
        with redirect_stdout(io.StringIO()):
            self.assertEqual(main([str(self.fov_run), "--force", "--no-html"]), 0)
        try:
            self.assertFalse(self.fov_report.exists())
            self.assertTrue((self.fov_run/"tracking_analysis"/"findings.json").is_file())
        finally:
            pipeline.analyse(self.fov_run, force=True)

    def test_a_missing_echarts_skips_the_report_with_a_note(self):
        missing = self.tmp/"no_such_echarts.min.js"
        try:
            with mock.patch.object(report, "echarts_path", return_value=missing):
                document = pipeline.analyse(self.fov_run, force=True)
            self.assertFalse(self.fov_report.exists())
            self.assertTrue(any("report.html not written" in n for n in document["notes"]))
        finally:
            pipeline.analyse(self.fov_run, force=True)

    def test_controllers_without_hooks_get_cards_with_reasons(self):
        run = build_run(self.tmp/"example", with_faults(duration_s=20, controller="example"))
        pipeline.analyse(run)
        specs = read_report_data(run/"tracking_analysis"/"report.html")["charts"]["charts"]
        self.assertIn("diagnostics", specs["controller_terms"]["unavailable"])
        self.assertIn("loop_model", specs["loop_bode"]["unavailable"])
        self.assertNotIn("unavailable", specs["controller_output"])

    def test_findings_carry_time_windows_where_they_happen(self):
        run = build_run(self.tmp/"capture", with_faults(duration_s=20, capture_offset_ns=-16_000_000))
        document = pipeline.analyse(run)
        finding = next(f for f in document["findings"] if f["id"] == "tracker.capture_time_mismatch")
        start, end = finding["evidence"]["time_window_s"]
        self.assertLessEqual(0.0, start)
        self.assertLess(start, end)
        self.assertLessEqual(end, document["run"]["duration_s"])


class EmbeddingTests(unittest.TestCase):
    def test_json_cannot_close_its_script_element(self):
        text = report.embed_json({"claim": "</script><script>alert(1)</script> & <!--"})
        self.assertNotIn("<", text)
        self.assertNotIn(">", text)
        self.assertEqual(json.loads(text)["claim"], "</script><script>alert(1)</script> & <!--")

    def test_script_text_cannot_close_its_element(self):
        self.assertNotIn("</script", report.embed_script('var s = "</script>"; var t = "</SCRIPT>";').lower())

    def test_non_finite_numbers_are_refused_not_written_as_nan(self):
        with self.assertRaises(ValueError):
            report.embed_json({"x": float("nan")})
        self.assertEqual(charts.values([1.0, float("nan"), float("inf"), 0.123456789]), [1.0, None, None, 0.12346])

    def test_findings_name_only_known_charts(self):
        with self.assertRaises(ValueError):
            Finding("tracker.bias", "tracker", "problem", "high", "claim", {}, ["no_such_chart"])


class DecimationTests(unittest.TestCase):
    def test_short_series_are_unchanged(self):
        x = np.arange(100.0)
        y = np.sin(x)
        xs, ys, thinned = decimate(x, y, 1000)
        self.assertFalse(thinned)
        np.testing.assert_array_equal(xs, x)
        np.testing.assert_array_equal(ys, y)

    def test_endpoints_and_extremes_survive(self):
        rng = np.random.default_rng(5)
        x = np.arange(50_000) * 0.008
        y = rng.normal(0, 1, x.size)
        y[12_345], y[33_333] = 40.0, -35.0          # isolated spikes
        xs, ys, thinned = decimate(x, y, 1000)
        self.assertTrue(thinned)
        self.assertLessEqual(xs.size, 1000 + 4)
        self.assertEqual((xs[0], ys[0]), (x[0], y[0]))
        self.assertEqual((xs[-1], ys[-1]), (x[-1], y[-1]))
        self.assertEqual(ys.max(), 40.0)
        self.assertEqual(ys.min(), -35.0)
        self.assertTrue(np.all(np.diff(xs) > 0))

    def test_gaps_stay_gaps_and_each_run_keeps_its_ends_and_extremes(self):
        x = np.arange(30_000, dtype=float)
        y = np.cos(x / 500.0)
        y[10_000:12_000] = np.nan
        y[5_000] = 9.0
        y[20_000] = -9.0
        xs, ys, _ = decimate(x, y, 800)
        gaps = np.flatnonzero(np.isnan(ys))
        self.assertEqual(gaps.size, 1)
        before, after = xs[:gaps[0]], xs[gaps[0] + 1:]
        self.assertEqual((before[0], before[-1]), (0.0, 9_999.0))
        self.assertEqual((after[0], after[-1]), (12_000.0, 29_999.0))
        self.assertIn(9.0, ys)
        self.assertIn(-9.0, ys)

    def test_an_all_nan_series_is_empty(self):
        xs, ys, thinned = decimate(np.arange(5.0), np.full(5, np.nan), 2)
        self.assertEqual((xs.size, ys.size, thinned), (0, 0, False))


if __name__ == "__main__":
    unittest.main()
