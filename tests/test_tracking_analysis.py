"""Tracking analyser: synthetic faults, refusals, the CLI and the loop model.

Each synthetic run (tests/synthetic_tracking_run.py) closes the loop with the
real track controller and writes the recorder's formats with the real writers.
Every injected fault must be the top finding of its link; a clean run must
have no finding at all (the plan requires no tracker or controller finding).
"""
from __future__ import annotations

import csv
import io
import json
import math
import shutil
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import numpy as np

from synthetic_tracking_run import STEP, build_run, read_report_data, with_faults
from eo_debug.analysis import pipeline
from eo_debug.analysis.checks.loop import controller_polynomials, loop_response, plant_polynomials
from eo_debug.analysis.estimators import dominant_oscillation, robust_least_squares
from eo_debug.analysis.findings import ALL_IDS, FINDING_IDS, rank
from eo_debug.analysis.load import RunRefused

DURATION = 30.0

#: (finding id, faults, --target). Each fault is the top finding of its link.
FAULTS = (
    ("tracker.fov_scale", {"fov_used_deg": 52}, None),
    ("tracker.axis_scale_mismatch", {"axis_scale_y": 1.25}, None),
    ("tracker.bias", {"bias_px": (12.0, -6.0)}, None),
    ("tracker.sign_flip", {"sign_flip_x": True}, None),
    ("tracker.noise", {"noise_px": 5.0}, None),
    ("tracker.wrong_target", {"follow": "other_target"}, "single_target"),
    ("tracker.target_switch", {"switch_to": "other_target", "switch_every_s": 8.0}, None),
    ("tracker.capture_time_mismatch", {"capture_offset_ns": -16_000_000}, None),
    ("tracker.fov_claim_mismatch", {"fov_claim_offset_rad": 0.05}, None),
    ("tracker.latency_high", {"latency_s": 0.1}, None),
    ("tracker.lag", {"lag_frames": 3}, None),
    ("tracker.ff_units", {"ff": "rad_as_deg"}, None),
    ("tracker.ff_scale", {"ff_scale": 1.6}, None),
    ("tracker.ff_sign", {"ff": "sign"}, None),
    ("tracker.ff_lag", {"ff_lag_frames": 3}, None),
    ("tracker.ff_camera_rotation", {"ff_camera_rotation": 1.0}, None),
    ("tracker.refusals", {"refuse_every": 7}, None),
    ("simulator.metadata_fov_stale", {"stale_metadata": (12.0, 14.0)}, None),
    ("simulator.gyro_mismatch", {"gyro_scale": 1.2}, None),
    ("simulator.encoder_mismatch", {"encoder_offset_rad": 0.01}, None),
    ("controller.wrong_direction", {"controller_sign": -1.0, "pid": {"kp": [1.0, 1.0], "ki": [0.0, 0.0]}}, None),
    ("controller.errors", {"controller_error_every_s": 5.0}, None),
    ("controller.slow_call", {"call_ns": 6_000_000}, None),
    ("controller.reset_storm", {"gyro_toggle_s": 0.5}, None),
    ("controller.compensation_error", {"controller_age_error_s": 0.06}, None),
    ("controller.saturation", {"pid": {"max_rate_rad_s": [0.06, 0.06]}}, None),
    ("controller.deadband_limit_cycle",
     {"pid": {"deadband_px": 8.0, "kp": [0.5, 0.5], "ki": [8.0, 8.0], "integral_limit_rad_s": 0.5}}, None),
    ("motors.lag", {"motor_tau_s": 0.12}, None),
    ("motors.gain", {"motor_gain": 0.7}, None),
    ("motors.saturation", {"motor_max_rate": (0.07, 0.07), "pid": {"max_rate_rad_s": [0.07, 0.07]}}, None),
    ("outcome.oscillation", {"pid": {"kp": [26.0, 26.0]}, "gyro_enabled": False}, None),
    ("outcome.steady_offset", {"bias_px": (10.0, 0.0)}, None),
    ("outcome.slow_settling", {"pid": {"kp": [0.5, 0.5], "ki": [0.0, 0.0]}, "initial_offset_deg": (6.0, 3.0)}, None),
    ("loop.low_phase_margin", {"pid": {"kp": [18.0, 18.0]}, "gyro_enabled": False}, None),
    ("loop.tracker_gain_destabilizes", {"pid": {"kp": [10.0, 10.0]}, "gyro_enabled": False, "fov_used_deg": 95}, None),
)


def _rows(path: Path) -> list[dict[str, str]]:
    return list(csv.DictReader(io.StringIO(path.read_text(encoding="utf-8"))))


class _Runs(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)

    def run_dir(self, name="run", **faults):
        return build_run(self.tmp/name, with_faults(duration_s=DURATION, **faults))


class SyntheticFaults(_Runs):
    def test_every_finding_id_has_a_synthetic_fault(self):
        self.assertEqual({finding for finding, *_ in FAULTS}, set(ALL_IDS))

    def test_clean_runs_have_no_finding(self):
        for controller in ("pid", "example"):
            with self.subTest(controller=controller):
                document = pipeline.analyse(self.run_dir(controller, controller=controller))
                self.assertEqual([f["id"] for f in document["findings"]], [])
                self.assertEqual(document["verdict"]["status"], "ok")
                self.assertEqual(document["verdict"]["sentence"], "No problem found.")
                self.assertEqual(document["run"]["tracked_target"], "single_target")

    def test_example_controller_skips_what_it_does_not_provide(self):
        document = pipeline.analyse(self.run_dir(controller="example"))
        skipped = {s["check"] for s in document["skipped_checks"]}
        self.assertIn("controller.compensation_error", skipped)
        self.assertIn("controller.saturation", skipped)
        self.assertIn("loop", skipped)
        self.assertEqual(document["run"]["loop_model"], "none")

    def test_direction_uses_the_error_the_controller_acts_on_inside_its_deadband(self):
        # The PID ignores errors inside its deadband; fitted against the raw error,
        # those arrivals drowned its response (about 0/s here, either sign on live
        # runs). Against the deadbanded error the response is the PID's -kp.
        document = pipeline.analyse(self.run_dir(bias_px=(10.0, 0.0), pid={"deadband_px": 3.0}), html=False)
        self.assertNotIn("controller.wrong_direction", [f["id"] for f in document["findings"]])
        response = document["metrics"]["controller"]["direction_slope_per_s"]["x"]["response_to_new_measurement"]
        self.assertLess(response, -7.0)
        self.assertGreater(response, -9.5)

    def test_an_oscillation_the_base_drives_is_reported_as_forced(self):
        # The vehicle yaws 1.1 deg at 4 Hz under the tower (as a carrying tower's
        # nudges do to a riding one): the tower removes most of it, and what is
        # left is the base's motion, not the loop ringing.
        document = pipeline.analyse(self.run_dir("sway", base_sway=(0.02, 4.0)), html=False)
        self.assertEqual([f["id"] for f in document["findings"]], ["outcome.oscillation"])
        evidence = document["findings"][0]["evidence"]
        self.assertTrue(evidence["forced_by_base"])
        self.assertAlmostEqual(evidence["base_motion"]["frequency_hz"], 4.0, delta=0.1)
        self.assertGreater(evidence["base_motion"]["rejected_share"], 0.5)
        self.assertIn("not a loop oscillation", document["findings"][0]["claim"])
        # The loop's own oscillation (high gain, no gyro) is not blamed on the base.
        document = pipeline.analyse(self.run_dir("ringing", pid={"kp": [26.0, 26.0]}, gyro_enabled=False),
                                    html=False)
        ringing = next(f for f in document["findings"] if f["id"] == "outcome.oscillation")
        self.assertFalse(ringing["evidence"]["forced_by_base"])
        self.assertIsNone(ringing["evidence"]["base_motion"]["rejected_share"])


def _fault_test(finding, faults, target):
    def test(self):
        document = pipeline.analyse(self.run_dir(**faults), target=target)
        link = finding.split(".")[0]
        of_link = [f for f in document["findings"] if f["link"] == link]
        self.assertTrue(of_link, f"no {link} finding; skipped: {document['skipped_checks']}")
        self.assertEqual(of_link[0]["id"], finding, [(f["id"], f["severity"], f["confidence"]) for f in of_link])
        self.assertIn(of_link[0]["severity"], ("warning", "problem"))
        self.assertTrue(of_link[0]["evidence"])
        # The report draws every chart, including the ones that show this finding.
        data = read_report_data(self.tmp/"run"/"tracking_analysis"/"report.html")
        specs = data["charts"]["charts"]
        failed = {c: s["unavailable"] for c, s in specs.items() if "could not be drawn" in (s.get("unavailable") or "")}
        self.assertEqual(failed, {})
        for chart in of_link[0]["charts"]:
            self.assertNotIn("unavailable", specs[chart], f"{finding}: chart {chart} is not drawn")
        for f in document["findings"]:
            window = f["evidence"].get("time_window_s")
            if window is not None:
                self.assertLessEqual(window[0], window[1], f["id"])
                self.assertGreaterEqual(window[1], 0.0, f["id"])
                self.assertLessEqual(window[0], document["run"]["duration_s"], f["id"])
    return test


for _finding, _faults, _target in FAULTS:
    setattr(SyntheticFaults, f"test_{_finding.replace('.', '_')}", _fault_test(_finding, _faults, _target))


class Verdicts(_Runs):
    def test_fov_fault_verdict_names_the_fov_and_the_loop_gain(self):
        document = pipeline.analyse(self.run_dir(fov_used_deg=52))
        verdict = document["verdict"]
        self.assertEqual(verdict["top_finding"], "tracker.fov_scale")
        self.assertIn("about 52 deg FOV while camera 1 was at 70 deg", verdict["sentence"])
        self.assertIn("effective loop gain", verdict["sentence"])
        self.assertAlmostEqual(verdict["key_metrics"]["tracker_fov_used_deg"], 52, delta=0.5)

    def test_unstable_loop_verdict_is_the_cause_not_the_saturation(self):
        document = pipeline.analyse(self.run_dir(pid={"kp": [26.0, 26.0]}, gyro_enabled=False))
        self.assertEqual(document["verdict"]["top_finding"], "loop.low_phase_margin")

    def test_a_tracker_locked_on_scenery_is_not_absorbed_by_the_correction(self):
        document = pipeline.analyse(self.run_dir(track_scenery=True))
        self.assertIsNone(document["run"]["tracked_target"])
        self.assertEqual(document["verdict"]["top_finding"], "tracker.wrong_target")
        nearest = document["findings"][0]["evidence"]["nearest"]
        self.assertEqual(nearest["target"], "single_target")
        self.assertGreater(nearest["median_deg"], 1.0)

    def test_a_symptom_is_never_the_named_cause(self):
        document = pipeline.analyse(self.run_dir(bias_px=(10.0, 0.0)))
        verdict = document["verdict"]
        self.assertEqual(verdict["top_finding"], "tracker.bias")
        self.assertEqual(verdict["symptom"], "outcome.steady_offset")
        self.assertIn("It shows as: once settled, the target sat", verdict["sentence"])

    def test_stale_metadata_is_never_blamed_on_the_tracker(self):
        document = pipeline.analyse(self.run_dir(stale_metadata=(12.0, 14.0)))
        ids = [f["id"] for f in document["findings"]]
        self.assertIn("simulator.metadata_fov_stale", ids)
        self.assertNotIn("tracker.fov_claim_mismatch", ids)
        self.assertEqual(document["metrics"]["fov_honesty"]["tracker_mismatch"], 0)

    def test_ranking_puts_causes_before_symptoms(self):
        from eo_debug.analysis.findings import Finding
        symptom = Finding("controller.saturation", "controller", "problem", "high", "c", {"a": 1})
        cause = Finding("loop.low_phase_margin", "loop", "problem", "high", "c", {"a": 1})
        self.assertEqual([f.id for f in rank([symptom, cause])], ["loop.low_phase_margin", "controller.saturation"])
        self.assertEqual(list(FINDING_IDS), ["tracker", "simulator", "controller", "motors", "outcome", "loop"])


class Refusals(_Runs):
    def test_incomplete_recording_is_refused(self):
        with self.assertRaisesRegex(RunRefused, "incomplete.*steps: 3 dropped"):
            pipeline.analyse(self.run_dir(incomplete=True))

    def test_recording_still_running_is_refused(self):
        run = self.run_dir()
        path = run/"operator/tracking_debug/run.json"
        document = json.loads(path.read_text(encoding="utf-8"))
        document["recording"] = {"complete": False, "state": "recording"}
        path.write_text(json.dumps(document), encoding="utf-8")
        with self.assertRaisesRegex(RunRefused, "never finished"):
            pipeline.analyse(run)

    def test_truncated_file_is_refused(self):
        run = self.run_dir()
        path = run/"operator/tracking_debug/steps.csv"
        lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
        path.write_text("".join(lines[:-5]), encoding="utf-8")
        with self.assertRaisesRegex(RunRefused, "steps.csv has .* rows but the recorder wrote"):
            pipeline.analyse(run)

    def test_missing_target_sizes_and_incomplete_truth_are_refused(self):
        run = self.run_dir()
        (run/"truth_targets.json").rename(run/"truth_targets.moved")
        with self.assertRaisesRegex(RunRefused, "truth_targets.json is missing"):
            pipeline.analyse(run)
        (run/"truth_targets.moved").rename(run/"truth_targets.json")
        summary = run/"scene_summary.txt"
        text = summary.read_text(encoding="utf-8").replace("ground_truth_complete: true", "ground_truth_complete: false")
        summary.write_text(text, encoding="utf-8")
        with self.assertRaisesRegex(RunRefused, "incomplete ground truth"):
            pipeline.analyse(run)

    def test_not_a_debug_run_and_unknown_target_are_refused(self):
        run = self.run_dir()
        with self.assertRaisesRegex(RunRefused, "no such truth target"):
            pipeline.analyse(run, target="sumo_vehicle7")
        (run/"run.json").write_text(json.dumps({"debug_tracking": False}), encoding="utf-8")
        with self.assertRaisesRegex(RunRefused, "not a --debug-tracking run"):
            pipeline.analyse(run)

    def test_older_runs_reconstruct_the_loop_model(self):
        run = self.run_dir()
        path = run/"operator/tracking_debug/run.json"
        document = json.loads(path.read_text(encoding="utf-8"))
        recorded = document.pop("loop_model")
        document.pop("loop_model_error")
        path.write_text(json.dumps(document), encoding="utf-8")
        result = pipeline.analyse(run)
        self.assertEqual(result["run"]["loop_model"], "reconstructed")
        self.assertTrue(any("rebuilt offline" in note for note in result["notes"]))
        self.assertEqual(recorded["kp"], [8.0, 8.0])


class Cli(_Runs):
    def main(self, *args):
        from eo_cli.analyze_tracking import main
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            try:
                code = main([str(a) for a in args])
            except SystemExit as stop:
                code = stop.code
        return code, out.getvalue(), err.getvalue()

    def test_writes_the_analysis_and_refuses_to_overwrite_it(self):
        run = self.run_dir(fov_used_deg=52)
        code, out, _ = self.main(run)
        self.assertEqual(code, 0)
        self.assertIn("Most likely cause: the tracker used about 52 deg FOV", out)
        output = run/"tracking_analysis"
        self.assertEqual(sorted(p.name for p in output.iterdir()),
                         ["findings.json", "measurements.csv", "report.html", "signals.csv", "summary.txt"])
        self.assertIn("Report: ", out)
        self.assertEqual(json.loads((output/"findings.json").read_text(encoding="utf-8"))["schema_version"], 1)
        code, _, err = self.main(run)
        self.assertEqual(code, 2)
        self.assertIn("pass --force", err)
        code, _, _ = self.main(run, "--force")
        self.assertEqual(code, 0)
        self.assertFalse((run/".tracking_analysis.tmp").exists())

    def test_signal_files_keep_sequence_numbers_exact(self):
        run = self.run_dir()
        self.main(run)
        packets = {row["seq"] for row in _rows(run/"operator/tracking_debug/packets.csv")}
        rows = _rows(run/"tracking_analysis/measurements.csv")
        self.assertEqual({row["seq"] for row in rows}, packets)
        steps = _rows(run/"tracking_analysis/signals.csv")
        tracked = [row for row in steps if row["tracked_target"] == "single_target"]
        self.assertTrue(tracked)
        self.assertLess(max(abs(float(r["true_error_x_px"])) for r in tracked[-500:]), 10)

    def test_refusal_and_bad_config_exit_with_a_message(self):
        run = self.run_dir(incomplete=True)
        code, _, err = self.main(run)
        self.assertEqual(code, 2)
        self.assertIn("Run refused: the recording is incomplete", err)
        bad = self.tmp/"bad.json"
        bad.write_text("{}", encoding="utf-8")
        code, _, err = self.main(self.run_dir("other"), "--config", bad)
        self.assertEqual(code, 2)
        self.assertIn("Analysis configuration is invalid", err)


class LoopModel(unittest.TestCase):
    def test_plant_matches_a_fine_simulation(self):
        gain, tau, delay = 0.8, 0.05, 0.013          # fractional delay: 1 step + 5 ms
        num, den = plant_polynomials(gain, tau, delay, STEP)
        u = np.zeros(200)
        u[10:] = 1.0
        y = np.zeros(200)            # sum(den[j] y[n-j]) = sum(num[i] u[n-i])
        for n in range(200):
            acc = sum(num[i]*u[n - i] for i in range(len(num)) if n - i >= 0)
            acc -= sum(den[j]*y[n - j] for j in range(1, len(den)) if n - j >= 0)
            y[n] = acc/den[0]
        fine = 400                    # Euler at 20 us of the continuous plant
        h = STEP/fine
        theta = rate = 0.0
        reference = [0.0]
        for n in range(199):
            for k in range(fine):
                t = n*STEP + k*h
                held = 1.0 if t - delay >= 10*STEP else 0.0
                rate += h*(gain*held - rate)/tau
                theta += h*rate
            reference.append(theta)
        np.testing.assert_allclose(y, reference, atol=2e-4)

    def test_pid_polynomials_reproduce_the_tracking_pid(self):
        model = {"type": "pid", "step_s": STEP, "kp": [8.0, 8.0], "ki": [0.4, 0.4], "kd": [0.015, 0.015],
                 "derivative_filter_s": 0.04}
        nc, dc = controller_polynomials(model, 0, STEP)
        e = np.zeros(50)
        e[3:] = 0.01
        u = np.zeros(50)
        for n in range(50):
            acc = sum(nc[i]*e[n - i] for i in range(len(nc)) if n - i >= 0)
            acc -= sum(dc[j]*u[n - j] for j in range(1, len(dc)) if n - j >= 0)
            u[n] = acc/dc[0]
        integral = derivative = 0.0
        previous = None
        a = STEP/(0.04 + STEP)
        expected = []
        for value in e:
            d = 0.0 if previous is None else (value - previous)/STEP
            derivative += a*(d - derivative)
            integral += 0.4*value*STEP
            expected.append(-(8.0*value + integral + 0.015*derivative))
            previous = value
        np.testing.assert_allclose(u, expected, atol=1e-12)

    def test_proportional_loop_margin_matches_the_analytic_value(self):
        kp = 8.0
        nc, dc = np.array([-kp]), np.array([1.0])
        num, den = plant_polynomials(1.0, 0.0, STEP, STEP)
        result = loop_response(nc, dc, num, den, 1.0, 0, STEP, 4000)
        wc = 2*math.pi*result["crossover_hz"]
        self.assertAlmostEqual(wc, kp, delta=0.15)
        # Integrator, one-step delay and the zero-order hold: about 1.5 steps of lag.
        self.assertAlmostEqual(result["phase_margin_deg"], 90 - math.degrees(1.5*kp*STEP), delta=0.6)
        self.assertTrue(result["stable"])

    def test_no_integrator_is_not_a_pole_at_one_and_a_high_gain_is_unstable(self):
        model = {"type": "pid", "step_s": STEP, "kp": [0.5, 0.5], "ki": [0.0, 0.0], "kd": [0.015, 0.015],
                 "derivative_filter_s": 0.04}
        nc, dc = controller_polynomials(model, 0, STEP)
        num, den = plant_polynomials(1.0, 0.0, STEP, STEP)
        self.assertTrue(loop_response(nc, dc, num, den, 1.0, 0, STEP, 2000)["stable"])
        unstable = loop_response(np.array([-80.0]), np.array([1.0]), num, den, 1.0, 6, STEP, 2000)
        self.assertFalse(unstable["stable"])


class Estimators(unittest.TestCase):
    def test_robust_least_squares_recovers_two_regressors_despite_outliers(self):
        rng = np.random.default_rng(1)
        x1, x2 = rng.normal(size=400), rng.normal(size=400)
        y = 2.0*x1 - 0.5*x2 + 0.3 + rng.normal(0, 0.05, 400)
        y[::37] += 10
        fit = robust_least_squares([x1, x2, np.ones(400)], y)
        np.testing.assert_allclose(fit.coefficients, [2.0, -0.5, 0.3], atol=0.02)
        self.assertTrue(np.all(fit.se < 0.01))
        self.assertTrue(np.all(fit.weights[::37] == 0))

    def test_slow_drift_is_not_an_oscillation(self):
        fs = 125.0
        t = np.arange(0, 30, 1/fs)
        drift = 5*np.sin(2*math.pi*0.05*t)
        self.assertIsNone(dominant_oscillation(drift, fs, segment_s=10, min_hz=0.3))
        oscillating = drift + 2*np.sin(2*math.pi*1.6*t)
        found = dominant_oscillation(oscillating, fs, segment_s=10, min_hz=0.3)
        self.assertAlmostEqual(found.frequency_hz, 1.6, delta=0.05)
        self.assertAlmostEqual(found.amplitude, 2.0, delta=0.3)


if __name__ == "__main__":
    unittest.main()
