"""Scope guards for the default 25 fps and isolated opt-in 50 fps grids."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.config_loader import load_acquisition_config  # noqa: E402
from eo_acquisition.timing_profiles import (  # noqa: E402
    TimingProfileError,
    load_timing_profile,
    load_timing_profiles,
    timing_profile_name_from_argv,
)
from eo_runtime.world_generation import generate_world  # noqa: E402


class TimingProfileTests(unittest.TestCase):
    def test_baseline_remains_default_and_exact(self) -> None:
        default, profiles = load_timing_profiles(ROOT)
        self.assertEqual(default, "baseline_25fps")
        self.assertEqual(tuple(profiles), ("baseline_25fps", "camera_50fps"))
        profile = load_timing_profile(ROOT)
        self.assertEqual(
            (profile.basic_time_step_ms, profile.camera_period_ms,
             profile.imu_period_ms, profile.lrf_period_ms),
            (8, 40, 8, 40),
        )

    def test_opt_in_profile_changes_only_the_requested_timing_grid(self) -> None:
        baseline = load_acquisition_config(ROOT)
        high = load_acquisition_config(ROOT, "camera_50fps")
        self.assertEqual(high.basic_time_step_ms, 4)
        self.assertTrue(all(camera.sampling_period_ms == 20
                            for camera in high.cameras.values()))
        self.assertEqual(high.payload_imu.sampling_period_ms, 8)
        self.assertEqual(high.vehicle_imu.sampling_period_ms, 8)
        self.assertEqual(high.joint_state.sampling_period_ms, 8)
        self.assertEqual(high.lrf.sampling_period_ms, 40)
        for name in dt.CAMERA_NAMES:
            self.assertEqual(high.cameras[name].width_px, baseline.cameras[name].width_px)
            self.assertEqual(high.cameras[name].height_px, baseline.cameras[name].height_px)
            self.assertEqual(high.cameras[name].output, baseline.cameras[name].output)
            self.assertEqual(high.cameras[name].fov_presets_rad,
                             baseline.cameras[name].fov_presets_rad)
            self.assertEqual(high.cameras[name].initial_fov_rad,
                             baseline.cameras[name].initial_fov_rad)
        self.assertEqual(high.pan_motor, baseline.pan_motor)
        self.assertEqual(high.tilt_motor, baseline.tilt_motor)

    def test_both_profiles_keep_five_steps_per_camera_frame(self) -> None:
        for name in ("baseline_25fps", "camera_50fps"):
            config = load_acquisition_config(ROOT, name)
            self.assertTrue(all(config.steps_per_sample(camera) == 5
                                for camera in dt.CAMERA_NAMES))


    def test_profile_argument_is_explicit_and_unique(self) -> None:
        self.assertIsNone(timing_profile_name_from_argv(["--results-dir=x"]))
        self.assertEqual(
            timing_profile_name_from_argv(["--timing-profile=camera_50fps"]),
            "camera_50fps",
        )
        with self.assertRaises(TimingProfileError):
            timing_profile_name_from_argv([
                "--timing-profile=baseline_25fps", "--timing-profile=camera_50fps"])

    def test_unknown_profile_is_refused(self) -> None:
        with self.assertRaises(TimingProfileError):
            load_timing_profile(ROOT, "silent_typo")

    def test_runtime_world_changes_only_step_and_two_controller_arguments(self) -> None:
        for example in ("single_drone", "multi_drone"):
            source = ROOT / "worlds" / f"{example}.wbt"
            with self.subTest(example=example), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / "profile.wbt"
                generate_world(source, output, "camera_50fps")
                generated = output.read_text(encoding="utf-8")
                original = source.read_text(encoding="utf-8")
                self.assertIn("basicTimeStep 4", generated)
                self.assertNotIn("basicTimeStep 8", generated)
                self.assertEqual(generated.count('"--timing-profile=camera_50fps"'), 2)
                restored = generated.replace("basicTimeStep 4", "basicTimeStep 8").replace(
                    '"--timing-profile=camera_50fps"',
                    '"--timing-profile=baseline_25fps"',
                )
                self.assertEqual(restored, original)


if __name__ == "__main__":
    unittest.main()
