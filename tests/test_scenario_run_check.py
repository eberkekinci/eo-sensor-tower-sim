"""The public checker must reject incomplete truth, stale configs and bad run health."""
import csv
import json
from pathlib import Path
import shutil
import tempfile
import unittest
import yaml
from eo_cli.check_scenario_run import check_run

ROOT = Path(__file__).resolve().parents[1]

class ScenarioRunCheckTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        shutil.copytree(ROOT / "config", self.root / "config")
        self.scenario = self.root / "config/scenarios/checker.yaml"
        data = yaml.safe_load((ROOT / "config/scenarios/moving_cars.yaml").read_text(encoding="utf-8"))
        data["air_targets"]["fleet"][0].update(id="target", **{"def":"TARGET"})
        data["air_targets"]["fleet"][0]["motion"]["position_m"] = [18,0,3]
        self.scenario.write_text(yaml.safe_dump({"air_targets":data["air_targets"]}), encoding="utf-8")
        self.run = self.root / "run"; (self.run / "operator").mkdir(parents=True)
        commit = yaml.safe_load((self.root / "config/simulation.yaml").read_text(encoding="utf-8"))["simulation"]["simulator_build"]["minimum_commit"]
        (self.run / "run.json").write_text(json.dumps(dict(example="checker",duration_s=.04,
            timing_profile="baseline_25fps",paced=True,command=["webots","--mode=fast"],webots_commit=commit)), encoding="utf-8")
        fields = ["sim_time_s", "target_x_m", "target_y_m", "target_z_m"]
        for label in ("vehicle","sensor_head"):
            fields += [f"{label}_{axis}_m" for axis in "xyz"]
            fields += [f"{label}_r{i}c{j}" for i in range(3) for j in range(3)]
        self.truth = self.run / "ground_truth.csv"
        with self.truth.open("w", encoding="utf-8", newline="") as f:
            w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
            for i in range(6):
                row=dict.fromkeys(fields,0); row.update(sim_time_s=i*.008,target_x_m=18,target_z_m=3)
                w.writerow(row)
        fields = ["stream","capacity","published","consumed","depth","high_water_mark","dropped_oldest","consumer_errors"]
        with (self.run / "operator/queue_stats.csv").open("w", encoding="utf-8", newline="") as f:
            w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
            for name in ("cam1_rgb","cam2_mono","cam3_mono","payload_imu","vehicle_imu","pan_tilt_state","gimbal_state","lrf_range","sensor_geometry"):
                count=1 if name.startswith("cam") or name in ("lrf_range","sensor_geometry") else 5
                w.writerow(dict(stream=name,capacity=8,published=count,consumed=count,depth=0,high_water_mark=1,dropped_oldest=0,consumer_errors=0))
        (self.run / "operator/network_summary.txt").write_text("\n".join((
            "pipeline_shutdown_clean: True","command_thread_joined_cleanly: True",
            "paced_emitter_enabled: True","paced_emitter_joined_cleanly: True",
            "paced_emitter_dropped_batches: 0","paced_emitter_invalidated: False","errors=0")), encoding="utf-8")
        (self.run / "scene_summary.txt").write_text("completed_sim_time_s: 0.040000\n", encoding="utf-8")
        (self.run / "webots.log").write_text("[scene] complete\n", encoding="utf-8")

    def test_complete_truth_and_health_pass(self):
        self.assertTrue(all(check_run(self.root,"checker",self.run)["checks"].values()))

    def test_missing_or_wrong_timestamp_row_fails(self):
        original=self.truth.read_text(encoding="utf-8")
        for text in (original.rsplit("\n",2)[0]+"\n", original.replace("0.008,", "0.009,")):
            self.truth.write_text(text, encoding="utf-8")
            self.assertFalse(check_run(self.root,"checker",self.run)["checks"]["truth_grid_complete"])

    def test_changed_configuration_and_nonfinite_target_fail(self):
        data=yaml.safe_load(self.scenario.read_text(encoding="utf-8"));data["air_targets"]["fleet"][0]["motion"]["position_m"]=[19,0,3]
        self.scenario.write_text(yaml.safe_dump(data), encoding="utf-8")
        self.assertFalse(check_run(self.root,"checker",self.run)["checks"]["scripted_positions_match_current_configuration"])
        self.truth.write_text(self.truth.read_text(encoding="utf-8").replace(",18,", ",nan,"), encoding="utf-8")
        report = check_run(self.root,"checker",self.run)
        self.assertFalse(report["checks"]["scripted_positions_match_current_configuration"])
        self.assertIsNone(report["scripted_position_max_abs_error_m"]["target"])
        json.dumps(report, allow_nan=False)

    def test_unknown_stream_cannot_replace_a_required_camera(self):
        path=self.run / "operator/queue_stats.csv"
        path.write_text(path.read_text(encoding="utf-8").replace("cam1_rgb,8,1,1", "unknown,8,5,5"), encoding="utf-8")
        self.assertFalse(check_run(self.root,"checker",self.run)["checks"]["exact_acquisition_counts_bounded_empty_queues"])

    def test_warning_and_invalidation_fail(self):
        (self.run / "webots.log").write_text("WARNING: bad scene\n", encoding="utf-8")
        (self.run / "scene_summary.txt").write_text("completed_sim_time_s: 0.040000\nINVALIDATED: interruption\n", encoding="utf-8")
        checks=check_run(self.root,"checker",self.run)["checks"]
        self.assertFalse(checks["no_runtime_warnings"]);self.assertFalse(checks["completed_without_invalidation"])

if __name__ == "__main__": unittest.main()
