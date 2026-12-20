"""The city control scorer accepts a clean measurement probe and catches each gap."""
from __future__ import annotations

import copy
import json
from pathlib import Path
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from tools.validation.score_moving_cars_control import score  # noqa: E402

RELEASE = yaml.safe_load((ROOT / "config/simulation.yaml").read_text(encoding="utf-8"))[
    "simulation"]["simulator_build"]["release_family"]

#: 75 measurements + 1 FOV request are valid; 1 unsupported bearing is refused.
PROBE = {
    "mode_confirmed": True, "operator_modes": ["MANUAL", "TRACKER"],
    "tracker_sent": 77, "measurements_sent": 75,
    "fov_sent": True, "bad_sent": True, "stop_sent": True,
    "peak_commanded_pan_rate_rad_s": 0.42, "pan_change_rad": 1.1,
    "timeout_decay_observed": True, "settled_peak_commanded_pan_rate_rad_s": 0.0,
    "fov_cam1_final_deg": 60.0,
}
OPERATOR = {
    "profile": "measurement",
    "operator": {"tracker_valid": 76, "tracker_applied": 76, "rejected": 1,
                 "authority_auto_tracker": 1, "tracking_expired": 1},
    "final": {"mode": "MANUAL"},
}
NETWORK = {"commands_polled": 77, "commands_accepted_by_safety_layer": 76,
           "pipeline_shutdown_clean": True}


class ControlScoreTests(unittest.TestCase):
    def score(self, probe=None, operator=None, network=None, identity=None) -> dict:
        with tempfile.TemporaryDirectory() as temporary:
            run, probe_dir = Path(temporary) / "run", Path(temporary) / "probe"
            (run / "operator").mkdir(parents=True)
            probe_dir.mkdir()
            (run / "run.json").write_text(json.dumps(identity or {
                "example": "moving_cars", "command": ["webots", "--mode=fast"],
                "webots_release_family": RELEASE}), encoding="utf-8")
            (probe_dir / "control_probe.json").write_text(json.dumps(probe or PROBE), encoding="utf-8")
            (run / "operator/operator_summary.json").write_text(
                json.dumps(operator or OPERATOR), encoding="utf-8")
            (run / "operator/network_summary.txt").write_text("".join(
                f"{key}: {value}\n" for key, value in (network or NETWORK).items()), encoding="utf-8")
            return score(run, probe_dir)

    def changed(self, source: dict, path: tuple[str, ...], value) -> dict:
        result = copy.deepcopy(source)
        target = result
        for key in path[:-1]:
            target = target[key]
        target[path[-1]] = value
        return result

    def test_clean_measurement_probe_passes_every_check(self) -> None:
        result = self.score()
        self.assertEqual(result["status"], "PASS", result["checks"])
        self.assertEqual(result["metrics"]["invalid_measurement_refused_before_motor_safety"], 1)

    def test_each_missing_property_fails_its_own_check(self) -> None:
        cases = {
            "tracker_authority_observed": dict(operator=self.changed(
                OPERATOR, ("operator", "authority_auto_tracker"), 0)),
            "movement_applied": dict(probe=self.changed(PROBE, ("pan_change_rad",), 0.1)),
            "timeout_decay": dict(operator=self.changed(
                OPERATOR, ("operator", "tracking_expired"), 0)),
            "camera_1_fov_slew": dict(probe=self.changed(PROBE, ("fov_cam1_final_deg",), 70.0)),
            "operator_all_stop": dict(operator=self.changed(OPERATOR, ("final", "mode"), "TRACKER")),
            "clean_pipeline_shutdown": dict(network=self.changed(
                NETWORK, ("pipeline_shutdown_clean",), False)),
            "measurement_input_profile": dict(operator=self.changed(OPERATOR, ("profile",), "manual")),
        }
        for check, change in cases.items():
            with self.subTest(check=check):
                result = self.score(**change)
                self.assertEqual(result["status"], "FAIL")
                self.assertFalse(result["checks"][check])
                self.assertEqual([name for name, ok in result["checks"].items() if not ok], [check])

    def test_decay_requires_observed_timeout_and_settled_zero(self) -> None:
        for change in (("timeout_decay_observed", False),
                       ("settled_peak_commanded_pan_rate_rad_s", 0.05)):
            with self.subTest(change=change):
                self.assertFalse(self.score(probe=self.changed(PROBE, change[:1], change[1]))
                                 ["checks"]["timeout_decay"])

    def test_invalid_input_must_be_refused_exactly_once(self) -> None:
        # A second refusal, e.g. a valid packet refused as stale, is a failure.
        operator = self.changed(OPERATOR, ("operator", "tracker_valid"), 75)
        operator["operator"]["tracker_applied"] = 75
        network = self.changed(NETWORK, ("commands_accepted_by_safety_layer",), 75)
        result = self.score(operator=operator, network=network)
        self.assertFalse(result["checks"]["one_invalid_measurement_refused"])
        # A lost datagram leaves polled short of what the probe sent.
        result = self.score(probe=self.changed(PROBE, ("tracker_sent",), 78))
        self.assertFalse(result["checks"]["one_invalid_measurement_refused"])

    def test_valid_input_ignored_under_manual_fails(self) -> None:
        operator = self.changed(OPERATOR, ("operator", "tracker_applied"), 70)
        network = self.changed(NETWORK, ("commands_accepted_by_safety_layer",), 70)
        result = self.score(operator=operator, network=network)
        self.assertFalse(result["checks"]["all_valid_tracker_inputs_applied"])

    def test_missing_network_counter_is_an_error_not_a_pass(self) -> None:
        network = {key: value for key, value in NETWORK.items() if key != "commands_polled"}
        with self.assertRaisesRegex(ValueError, "commands_polled"):
            self.score(network=network)


if __name__ == "__main__":
    unittest.main()
