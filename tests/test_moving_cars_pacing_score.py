"""The full-load gate accepts exact cadence and detects a delayed release."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from tools.validation.score_moving_cars_pacing import score  # noqa: E402


class PacingScoreTests(unittest.TestCase):
    def test_approved_grid_and_late_release(self) -> None:
        commit = yaml.safe_load((ROOT / "config/simulation.yaml").read_text(encoding="utf-8"))["simulation"]["simulator_build"]["minimum_commit"]
        with tempfile.TemporaryDirectory() as temporary:
            run = Path(temporary)
            operator = run / "operator"
            operator.mkdir()
            (run / "run.json").write_text(json.dumps({
                "example": "moving_cars", "timing_profile": "baseline_25fps", "paced": True,
                "webots_commit": commit, "command": ["webots"], "duration_s": 120.0,
                "pedestrians": [{}] * 6, "sumo": {"settings": yaml.safe_load(
                    (ROOT / "config/scenarios/moving_cars.yaml").read_text(encoding="utf-8"))["traffic"]},
            }), encoding="utf-8")
            (run / "scene_summary.txt").write_text(
                "pacing: paced\nsimulation_step_ms: 8\ncompleted_sim_time_s: 120.000000\n"
                "observed_realtime_factor: 1.000000\ninvalidated: 0\n", encoding="utf-8")
            summary = operator / "network_summary.txt"
            summary.write_text(
                "pipeline_shutdown_clean: True\n"
                "paced_emitter_enabled: True\n"
                "paced_emitter_joined_cleanly: True\n"
                "paced_emitter_released_batches: 15000\n"
                "paced_emitter_released_samples: 72120\n"
                "paced_emitter_dropped_batches: 0\n"
                "paced_emitter_invalidated: False\n"
                "paced_emitter_min_release_interval_ms: 6.005000\n"
                "paced_emitter_stacked_pairs: 0\n", encoding="utf-8")
            (run / "webots.log").write_text("INFO: clean\n", encoding="utf-8")
            streams = ("cam1_rgb", "cam2_mono", "cam3_mono", "lrf_range",
                       "payload_imu", "vehicle_imu", "pan_tilt_state", "gimbal_state",
                       "sensor_geometry")
            counts = {stream: (120 if stream == "sensor_geometry" else
                               3000 if stream.startswith("cam") or stream == "lrf_range" else 15000)
                      for stream in streams}
            with (operator / "queue_stats.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.DictWriter(file, fieldnames=("stream", "published", "delivered",
                              "consumed", "dropped_oldest", "consumer_errors"))
                writer.writeheader()
                for stream in streams:
                    count = counts[stream]
                    writer.writerow({"stream": stream, "published": count, "delivered": count,
                                     "consumed": count, "dropped_oldest": 0, "consumer_errors": 0})
            pacing = run / "pacing.csv"
            def write_pacing(delay_ms: float) -> None:
                with pacing.open("w", newline="", encoding="utf-8") as file:
                    writer = csv.DictWriter(file, fieldnames=("deadline_rel_s", "release_rel_s", "lateness_ms"))
                    writer.writeheader()
                    for step in range(1, 15001):
                        late = delay_ms if step == 50 else 0.0
                        writer.writerow({"deadline_rel_s": f"{step * .008:.6f}",
                                         "release_rel_s": f"{step * .008 + late / 1000:.6f}",
                                         "lateness_ms": late})
            wire_streams = {
                (f"{name}_metadata" if name.startswith("cam") else name): {
                    "received": counts[name], "expected": counts[name],
                    "min_kernel_arrival_interval_ms": (1000.0 if name == "sensor_geometry" else 31.0
                                                       if name.startswith("cam") or name == "lrf_range" else 7.0),
                    "stacked_pair_fraction": 0.0,
                    "sequence_gaps": 0, "missing_samples": 0, "malformed": 0,
                } for name in streams}
            arrival_path = run.parent / "arrival_score.json"
            arrival_path.write_text(json.dumps({"status": "PASS", "failures": [],
                "timestamp_source": "Linux SO_TIMESTAMPNS", "streams": wire_streams}), encoding="utf-8")
            write_pacing(0.0)
            self.assertEqual(score(run)["status"], "PASS")
            # A compatible descendant is eligible without changing the policy.
            from eo_runtime.build_policy import ancestry_receipt, load_build_policy
            identity_path = run / "run.json"
            original_identity = json.loads(identity_path.read_text(encoding="utf-8"))
            later = "f51cb7e4a624a5950289931ae917580488bdeac7"
            newer_identity = {**original_identity, "webots_commit": later,
                              "webots_release_family": "R2025a",
                              "webots_compatibility": ancestry_receipt(load_build_policy(ROOT), later, "github_compare")}
            identity_path.write_text(json.dumps(newer_identity), encoding="utf-8")
            self.assertEqual(score(run)["status"], "PASS")
            newer_identity.pop("webots_compatibility")
            identity_path.write_text(json.dumps(newer_identity), encoding="utf-8")
            self.assertEqual(score(run)["status"], "FAIL")
            identity_path.write_text(json.dumps(original_identity), encoding="utf-8")
            arrival_path.unlink()
            self.assertTrue(any(f.startswith("kernel wire arrival score is missing") for f in score(run)["failures"]))
            arrival_path.write_text(json.dumps({"status": "PASS", "failures": [],
                "timestamp_source": "Linux SO_TIMESTAMPNS", "streams": wire_streams}), encoding="utf-8")
            valid_summary = summary.read_text(encoding="utf-8")
            summary.write_text(valid_summary.replace("paced_emitter_enabled: True",
                                                     "paced_emitter_enabled: False"), encoding="utf-8")
            self.assertIn("paced emitter was not enabled", score(run)["failures"])
            summary.write_text(valid_summary, encoding="utf-8")
            # A run that recovered from an interruption kept its output flowing but
            # stays invalidated: it can never pass the timing gate.
            scene = run / "scene_summary.txt"
            valid_scene = scene.read_text(encoding="utf-8")
            scene.write_text(valid_scene.replace("invalidated: 0", "invalidated: 1")
                             + "interruption_recoveries: 1\n", encoding="utf-8")
            summary.write_text(valid_summary.replace(
                "paced_emitter_invalidated: False",
                "paced_emitter_invalidated: True\npaced_emitter_interruption_recoveries: 1"),
                encoding="utf-8")
            recovered = score(run)
            self.assertEqual(recovered["status"], "FAIL")
            self.assertIn("pacing invalidated", recovered["failures"])
            self.assertIn("paced emitter invalidated", recovered["failures"])
            scene.write_text(valid_scene, encoding="utf-8")
            summary.write_text(valid_summary, encoding="utf-8")
            write_pacing(50.0)
            failed = score(run)
            self.assertEqual(failed["status"], "FAIL")
            self.assertIn("max_lateness_ms exceeded limit", failed["failures"])
            self.assertIn("missed-deadline count exceeded limit", failed["failures"])


if __name__ == "__main__":
    unittest.main()
