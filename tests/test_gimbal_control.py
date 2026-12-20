'Unit tests for the EO gimbal command, safety, and limit-control layer.'

from __future__ import annotations

import copy
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from camera_fixtures import fix_camera  # noqa: E402
from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.config_loader import (  # noqa: E402
    ConfigError,
    build_config,
    load_documents,
)
from eo_acquisition.diagnostics import DiagnosticLog  # noqa: E402
from eo_acquisition.samples import FovSelection  # noqa: E402
from eo_gimbal_control import events as ev  # noqa: E402
from eo_gimbal_control.commands import (  # noqa: E402
    CenterCommand,
    FovCommand,
    MovementCommand,
    RejectReason,
    StopCommand,
    camera_name_for_id,
)
from eo_gimbal_control.config import (  # noqa: E402
    DECAY_EXPONENTIAL,
    EXPONENTIAL_ZERO_TIME_CONSTANTS,
    build_control_config,
    check_consistency,
)
from eo_gimbal_control.sources import (  # noqa: E402
    SCENARIO_DURATION_S,
    KeyboardSource,
    LocalSocketSource,
    ScriptedScenario,
    SocketParseError,
    parse_command_line,
)
from eo_gimbal_control.safety import (  # noqa: E402
    GimbalCommandController,
    LimitState,
    SafetyState,
    decay_factor,
    limit_shaped_rate,
    limit_state_for,
)

STEP_S = 0.008


def documents() -> tuple[dict, dict, dict]:
    """Fresh, independently mutable copies of the real configuration files."""
    return copy.deepcopy(load_documents(ROOT))


def quiet_log() -> DiagnosticLog:
    return DiagnosticLog("test_gimbal", capacity=4096, echo=False)


def build_controller(mutate=None, fixed_camera3: bool = False) -> GimbalCommandController:
    """A controller on the real `config/` values, optionally mutated first."""
    sensors, gimbal, simulation = documents()
    if mutate is not None:
        mutate(gimbal)
    if fixed_camera3:
        fix_camera(sensors)
    acquisition = build_config(sensors, gimbal, simulation)
    return GimbalCommandController(build_control_config(gimbal), acquisition, quiet_log())


class ConfigTest(unittest.TestCase):
    def test_real_configuration_loads(self) -> None:
        control = build_controller().control
        self.assertEqual(control.safety.timeout_s, 0.2)
        self.assertEqual(control.safety.decay_time_s, 0.1)
        self.assertTrue(control.safety.startup_zero)
        self.assertAlmostEqual(control.pan_limits.max_rad, math.radians(180.0))
        self.assertAlmostEqual(control.tilt_limits.min_rad, math.radians(-60.0))
        self.assertAlmostEqual(control.limit_approach.approach_region_rad, math.radians(5.0))

    def test_startup_zero_false_is_refused(self) -> None:
        def mutate(gimbal):
            gimbal["gimbal"]["command_safety"]["startup_zero"] = False
        with self.assertRaises(ConfigError) as caught:
            build_controller(mutate)
        self.assertIn("startup_zero", str(caught.exception))

    def test_unknown_decay_profile_is_refused(self) -> None:
        def mutate(gimbal):
            gimbal["gimbal"]["command_safety"]["decay_profile"] = "cubic"
        with self.assertRaises(ConfigError) as caught:
            build_controller(mutate)
        self.assertIn("decay_profile", str(caught.exception))

    def test_non_positive_timeout_and_decay_time_are_refused(self) -> None:
        for key in ("timeout_s", "decay_time_s"):
            with self.subTest(key=key):
                def mutate(gimbal, key=key):
                    gimbal["gimbal"]["command_safety"][key] = 0.0
                with self.assertRaises(ConfigError) as caught:
                    build_controller(mutate)
                self.assertIn(key, str(caught.exception))

    def test_deadband_must_fit_inside_the_center_approach_region(self) -> None:
        def mutate(gimbal):
            gimbal["gimbal"]["center"]["deadband_deg"] = 12.0
        with self.assertRaises(ConfigError) as caught:
            build_controller(mutate)
        self.assertIn("deadband_deg", str(caught.exception))

    def test_approach_region_larger_than_travel_is_refused(self) -> None:
        def mutate(gimbal):
            gimbal["gimbal"]["limit_approach"]["approach_region_deg"] = 90.0
        with self.assertRaises(ConfigError) as caught:
            build_controller(mutate)
        self.assertIn("tilt", str(caught.exception))

    def test_command_latest_only_false_is_refused(self) -> None:
        def mutate(gimbal):
            gimbal["gimbal"]["queues"]["command_latest_only"] = False
        with self.assertRaises(ConfigError) as caught:
            build_controller(mutate)
        self.assertIn("command_latest_only", str(caught.exception))

    def test_center_rate_outside_the_commandable_range_is_refused(self) -> None:
        """The center slew goes through the same reject-not-clamp adapter."""
        sensors, gimbal, simulation = documents()
        gimbal["gimbal"]["center"]["center_rate_rad_s"] = 1.6      # > tilt max 1.5708
        acquisition = build_config(sensors, gimbal, simulation)
        with self.assertRaises(ConfigError) as caught:
            check_consistency(build_control_config(gimbal), acquisition)
        self.assertIn("center_rate_rad_s", str(caught.exception))


class MovementValidationTest(unittest.TestCase):
    def setUp(self) -> None:
        self.controller = build_controller()

    def submit(self, command, now_s=1.0):
        return self.controller.submit(command, now_s)

    def test_valid_command_is_accepted_and_applied(self) -> None:
        self.assertIsNone(self.submit(MovementCommand(1.0, 1, 0.4, -0.2)))
        setpoint = self.controller.update(1.0, 0.0, 0.0)
        self.assertAlmostEqual(setpoint.pan_rate_rad_s, 0.4)
        self.assertAlmostEqual(setpoint.tilt_rate_rad_s, -0.2)
        self.assertIs(self.controller.safety_state, SafetyState.ACTIVE)

    def test_nan_and_infinite_rates_are_rejected(self) -> None:
        for label, pan, tilt in (("nan pan", math.nan, 0.0),
                                 ("inf tilt", 0.0, math.inf),
                                 ("-inf pan", -math.inf, 0.0)):
            with self.subTest(label):
                controller = build_controller()
                rejection = controller.submit(MovementCommand(1.0, 1, pan, tilt), 1.0)
                self.assertIsNotNone(rejection)
                self.assertIs(rejection.reason, RejectReason.NON_FINITE_RATE)
                setpoint = controller.update(1.0, 0.0, 0.0)
                self.assertEqual((setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s), (0.0, 0.0))
                self.assertIs(controller.safety_state, SafetyState.STARTUP_ZERO)

    def test_out_of_range_rate_is_rejected_not_clamped(self) -> None:
        rejection = self.submit(MovementCommand(1.0, 1, 5.0, 0.0))
        self.assertIs(rejection.reason, RejectReason.RATE_OUT_OF_RANGE)
        self.assertEqual(self.controller.update(1.0, 0.0, 0.0).pan_rate_rad_s, 0.0)

    def test_rejected_command_leaves_the_previous_one_in_force(self) -> None:
        self.submit(MovementCommand(1.0, 1, 0.3, 0.0))
        self.assertIsNotNone(self.submit(MovementCommand(1.05, 2, 99.0, 0.0), 1.05))
        self.assertAlmostEqual(self.controller.update(1.05, 0.0, 0.0).pan_rate_rad_s, 0.3)

    def test_rejected_command_still_ages_out_to_zero(self) -> None:
        """A sender that only ever sends invalid rates must not freeze the gimbal."""
        self.submit(MovementCommand(1.0, 1, 0.3, 0.0))
        for step in range(1, 60):
            now = 1.0 + step * STEP_S
            self.controller.submit(MovementCommand(now, 1 + step, 99.0, 0.0), now)
            setpoint = self.controller.update(now, 0.0, 0.0)
        self.assertEqual(setpoint.pan_rate_rad_s, 0.0)
        self.assertIs(self.controller.safety_state, SafetyState.TIMED_OUT)

    def test_sequence_numbers_must_advance(self) -> None:
        self.submit(MovementCommand(1.0, 5, 0.1, 0.0))
        for seq in (5, 4, 0):
            with self.subTest(seq=seq):
                rejection = self.submit(MovementCommand(1.0, seq, 0.2, 0.0))
                self.assertIs(rejection.reason, RejectReason.STALE_SEQ)
        self.assertIsNone(self.submit(MovementCommand(1.0, 6, 0.2, 0.0)))

    def test_sequence_space_is_shared_across_command_kinds(self) -> None:
        self.assertIsNone(self.submit(StopCommand(1.0, 10)))
        rejection = self.submit(MovementCommand(1.0, 9, 0.1, 0.0))
        self.assertIs(rejection.reason, RejectReason.STALE_SEQ)

    def test_malformed_sequence_numbers_are_rejected(self) -> None:
        for seq, reason in ((-1, RejectReason.NEGATIVE_SEQ),
                            (1.5, RejectReason.BAD_SEQ_TYPE),
                            (True, RejectReason.BAD_SEQ_TYPE)):
            with self.subTest(seq=seq):
                self.assertIs(self.submit(MovementCommand(1.0, seq, 0.1, 0.0)).reason, reason)

    def test_timestamp_discipline(self) -> None:
        for stamp, reason in ((math.nan, RejectReason.NON_FINITE_TIMESTAMP),
                              (math.inf, RejectReason.NON_FINITE_TIMESTAMP),
                              (-0.5, RejectReason.NEGATIVE_TIMESTAMP),
                              (2.0, RejectReason.FUTURE_TIMESTAMP)):
            with self.subTest(stamp=stamp):
                self.assertIs(self.submit(MovementCommand(stamp, 1, 0.1, 0.0)).reason, reason)

    def test_rejections_are_counted_by_reason_and_logged(self) -> None:
        self.submit(MovementCommand(1.0, 1, math.nan, 0.0))
        self.submit(MovementCommand(1.0, 2, 9.0, 0.0))
        self.assertEqual(self.controller.rejected_commands, 2)
        self.assertEqual(self.controller.rejected_by_reason,
                         {RejectReason.NON_FINITE_RATE.value: 1,
                          RejectReason.RATE_OUT_OF_RANGE.value: 1})
        self.assertEqual(self.controller.diagnostics.count(ev.EVENT_COMMAND_REJECTED), 2)


class FovCommandTest(unittest.TestCase):
    def setUp(self) -> None:
        self.controller = build_controller()
        self.cam1 = self.controller.acquisition.cameras[dt.STREAM_CAM1]
        self.cam2 = self.controller.acquisition.cameras[dt.STREAM_CAM2]

    def test_camera_id_maps_to_the_frozen_device_names(self) -> None:
        self.assertEqual(camera_name_for_id(1), dt.STREAM_CAM1)
        self.assertEqual(camera_name_for_id(2), dt.STREAM_CAM2)
        for bad in (0, 4, -1, 1.0, True, "1"):
            self.assertIsNone(camera_name_for_id(bad))

    def test_valid_preset_becomes_a_pending_selection(self) -> None:
        preset = self.cam2.fov_presets_rad[0]
        self.assertIsNone(self.controller.submit(FovCommand(1.0, 1, 2, preset), 1.0))
        pending = self.controller.take_pending_fov_selections()
        self.assertEqual(len(pending), 1)
        self.assertIsInstance(pending[0], FovSelection)
        self.assertEqual(pending[0].camera_name, dt.STREAM_CAM2)
        self.assertAlmostEqual(pending[0].fov_rad, preset)
        self.assertEqual(self.controller.take_pending_fov_selections(), ())

    def test_camera_three_zooms_to_a_preset(self) -> None:
        self.assertIsNone(self.controller.submit(FovCommand(1.0, 1, 3, math.radians(6.0)), 1.0))
        pending = self.controller.take_pending_fov_selections()
        self.assertEqual([selection.camera_name for selection in pending], [dt.STREAM_CAM3])
        self.controller.note_fov_applied(dt.STREAM_CAM3, math.radians(6.0))
        self.assertAlmostEqual(self.controller.report().active_fov_cam3_rad, math.radians(6.0))

    def test_a_fixed_camera_is_not_commandable(self) -> None:
        controller = build_controller(fixed_camera3=True)
        rejection = controller.submit(FovCommand(1.0, 1, 3, math.radians(8.0)), 1.0)
        self.assertIs(rejection.reason, RejectReason.CAMERA_NOT_COMMANDABLE)
        self.assertEqual(controller.take_pending_fov_selections(), ())
        self.assertAlmostEqual(controller.report().active_fov_cam3_rad, math.radians(8.0))

    def test_unknown_camera_id_is_rejected(self) -> None:
        for camera_id in (0, 4, -1):
            with self.subTest(camera_id=camera_id):
                controller = build_controller()
                rejection = controller.submit(FovCommand(1.0, 1, camera_id, 1.0), 1.0)
                self.assertIs(rejection.reason, RejectReason.UNKNOWN_CAMERA)

    def test_non_preset_and_out_of_envelope_fovs_are_rejected(self) -> None:
        in_envelope_non_preset = (self.cam1.fov_presets_rad[0] + self.cam1.fov_presets_rad[1]) / 2.0
        cases = ((in_envelope_non_preset, RejectReason.FOV_NOT_A_PRESET),
                 (self.cam1.max_fov_rad + 0.1, RejectReason.FOV_OUT_OF_ENVELOPE),
                 (math.nan, RejectReason.NON_FINITE_FOV),
                 (0.0, RejectReason.NON_FINITE_FOV))
        for fov, reason in cases:
            with self.subTest(fov=fov):
                controller = build_controller()
                self.assertIs(controller.submit(FovCommand(1.0, 1, 1, fov), 1.0).reason, reason)

    def test_reported_active_fov_follows_the_device_not_the_request(self) -> None:
        report = self.controller.report()
        self.assertAlmostEqual(report.active_fov_cam1_rad, self.cam1.initial_fov_rad)
        preset = self.cam1.fov_presets_rad[-1]
        self.controller.submit(FovCommand(1.0, 1, 1, preset), 1.0)
        self.assertAlmostEqual(self.controller.report().active_fov_cam1_rad,
                               self.cam1.initial_fov_rad)
        self.controller.note_fov_applied(dt.STREAM_CAM1, preset)
        self.assertAlmostEqual(self.controller.report().active_fov_cam1_rad, preset)
        with self.assertRaises(KeyError):
            self.controller.note_fov_applied("cam4_thermal", preset)

    def test_fov_command_does_not_disturb_gimbal_motion(self) -> None:
        self.controller.submit(MovementCommand(1.0, 1, 0.3, 0.1), 1.0)
        self.controller.submit(FovCommand(1.0, 2, 1, self.cam1.fov_presets_rad[0]), 1.0)
        setpoint = self.controller.update(1.0, 0.0, 0.0)
        self.assertAlmostEqual(setpoint.pan_rate_rad_s, 0.3)
        self.assertIs(self.controller.safety_state, SafetyState.ACTIVE)


class StartupTest(unittest.TestCase):
    def test_no_motion_before_the_first_movement_command(self) -> None:
        controller = build_controller()
        for step in range(200):
            setpoint = controller.update(step * STEP_S, 0.0, 0.0)
            self.assertEqual((setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s), (0.0, 0.0))
            self.assertIs(controller.safety_state, SafetyState.STARTUP_ZERO)
        self.assertIsNone(controller.report().command_age_s)
        self.assertEqual(controller.diagnostics.count(ev.EVENT_STARTUP_ZERO), 1)

    def test_non_movement_commands_alone_do_not_start_motion(self) -> None:
        controller = build_controller()
        controller.submit(FovCommand(0.1, 1, 1, controller.acquisition.cameras[
            dt.STREAM_CAM1].fov_presets_rad[0]), 0.1)
        setpoint = controller.update(0.1, 0.0, 0.0)
        self.assertEqual((setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s), (0.0, 0.0))
        self.assertIs(controller.safety_state, SafetyState.STARTUP_ZERO)

    def test_first_movement_command_is_logged(self) -> None:
        controller = build_controller()
        controller.submit(MovementCommand(0.1, 1, 0.2, 0.0), 0.1)
        controller.submit(MovementCommand(0.2, 2, 0.2, 0.0), 0.2)
        self.assertEqual(controller.diagnostics.count(ev.EVENT_FIRST_MOVEMENT_COMMAND), 1)


class FreshnessDecayTest(unittest.TestCase):
    def setUp(self) -> None:
        self.controller = build_controller()
        self.safety = self.controller.control.safety
        self.controller.submit(MovementCommand(1.0, 1, 0.8, -0.4), 1.0)

    def rate_at(self, now_s: float) -> tuple[float, float]:
        setpoint = self.controller.update(now_s, 0.0, 0.0)
        return setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s

    def test_rate_is_held_for_the_whole_freshness_timeout(self) -> None:
        for age in (0.0, 0.1, self.safety.timeout_s):
            with self.subTest(age=age):
                pan, tilt = self.rate_at(1.0 + age)
                self.assertAlmostEqual(pan, 0.8)
                self.assertAlmostEqual(tilt, -0.4)
                self.assertIs(self.controller.safety_state, SafetyState.ACTIVE)

    def test_linear_decay_is_proportional_on_both_axes(self) -> None:
        pan, tilt = self.rate_at(1.0 + self.safety.timeout_s + 0.05)   # half of decay_time_s
        self.assertAlmostEqual(pan, 0.4)
        self.assertAlmostEqual(tilt, -0.2)
        self.assertIs(self.controller.safety_state, SafetyState.TIMEOUT_DECAY)

    def test_decay_reaches_exactly_zero_and_stays_there(self) -> None:
        self.rate_at(1.0 + self.safety.timeout_s + 0.05)
        for age in (0.3, 0.5, 5.0, 60.0):
            with self.subTest(age=age):
                self.assertEqual(self.rate_at(1.0 + age), (0.0, 0.0))
                self.assertIs(self.controller.safety_state, SafetyState.TIMED_OUT)

    def test_decay_is_monotonic_and_never_retains_the_last_rate(self) -> None:
        previous = 1e9
        for step in range(80):
            pan, _ = self.rate_at(1.0 + step * STEP_S)
            self.assertLessEqual(pan, previous + 1e-12)
            previous = pan
        self.assertEqual(previous, 0.0)

    def test_decay_events_are_logged_once_each(self) -> None:
        for step in range(80):
            self.rate_at(1.0 + step * STEP_S)
        self.assertEqual(self.controller.diagnostics.count(ev.EVENT_TIMEOUT_DECAY_STARTED), 1)
        self.assertEqual(self.controller.diagnostics.count(ev.EVENT_TIMEOUT_DECAY_COMPLETE), 1)

    def test_a_fresh_command_mid_decay_restores_full_rate(self) -> None:
        self.assertLess(self.rate_at(1.0 + 0.25)[0], 0.8)
        self.controller.submit(MovementCommand(1.26, 2, 0.5, 0.0), 1.26)
        self.assertAlmostEqual(self.rate_at(1.26)[0], 0.5)
        self.assertIs(self.controller.safety_state, SafetyState.ACTIVE)

    def test_command_age_is_measured_in_simulation_time(self) -> None:
        self.controller.update(1.35, 0.0, 0.0)
        self.assertAlmostEqual(self.controller.report().command_age_s, 0.35)

    def test_exponential_profile(self) -> None:
        def mutate(gimbal):
            gimbal["gimbal"]["command_safety"]["decay_profile"] = DECAY_EXPONENTIAL
        controller = build_controller(mutate)
        safety = controller.control.safety
        controller.submit(MovementCommand(1.0, 1, 1.0, 0.0), 1.0)
        one_tau = 1.0 + safety.timeout_s + safety.decay_time_s
        self.assertAlmostEqual(controller.update(one_tau, 0.0, 0.0).pan_rate_rad_s,
                               math.exp(-1.0), places=9)
        zero_at = 1.0 + safety.timeout_s + EXPONENTIAL_ZERO_TIME_CONSTANTS * safety.decay_time_s
        self.assertEqual(controller.update(zero_at, 0.0, 0.0).pan_rate_rad_s, 0.0)
        self.assertIs(controller.safety_state, SafetyState.TIMED_OUT)

    def test_decay_factor_is_bounded(self) -> None:
        for since in (-1.0, 0.0, 0.01, 0.05, 0.099, 0.1, 10.0):
            self.assertTrue(0.0 <= decay_factor(since, self.safety) <= 1.0)


class StopTest(unittest.TestCase):
    def setUp(self) -> None:
        self.controller = build_controller()
        self.controller.submit(MovementCommand(1.0, 1, 0.8, 0.4), 1.0)

    def test_stop_zeroes_a_fresh_command(self) -> None:
        self.assertIsNone(self.controller.submit(StopCommand(1.0, 2), 1.0))
        setpoint = self.controller.update(1.0, 0.0, 0.0)
        self.assertEqual((setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s), (0.0, 0.0))
        self.assertIs(self.controller.safety_state, SafetyState.STOPPED)

    def test_stop_is_latched_until_a_new_movement_command(self) -> None:
        self.controller.submit(StopCommand(1.0, 2), 1.0)
        for step in range(1, 30):
            now = 1.0 + step * STEP_S
            self.assertEqual(self.controller.update(now, 0.0, 0.0).pan_rate_rad_s, 0.0)
        self.controller.submit(MovementCommand(1.3, 3, 0.2, 0.0), 1.3)
        self.assertAlmostEqual(self.controller.update(1.3, 0.0, 0.0).pan_rate_rad_s, 0.2)
        self.assertEqual(self.controller.diagnostics.count(ev.EVENT_STOP_RELEASED), 1)

    def test_an_fov_command_does_not_release_the_stop_latch(self) -> None:
        self.controller.submit(StopCommand(1.0, 2), 1.0)
        preset = self.controller.acquisition.cameras[dt.STREAM_CAM1].fov_presets_rad[0]
        self.controller.submit(FovCommand(1.0, 3, 1, preset), 1.0)
        self.assertEqual(self.controller.update(1.0, 0.0, 0.0).pan_rate_rad_s, 0.0)
        self.assertIs(self.controller.safety_state, SafetyState.STOPPED)

    def test_stop_before_any_movement_command_is_accepted(self) -> None:
        controller = build_controller()
        self.assertIsNone(controller.submit(StopCommand(0.5, 1), 0.5))
        self.assertEqual(controller.update(0.5, 0.0, 0.0).pan_rate_rad_s, 0.0)


class CenterTest(unittest.TestCase):
    """The center policy is a controlled local slew, not a position hold."""

    def setUp(self) -> None:
        self.controller = build_controller()
        self.center = self.controller.control.center

    def test_slew_runs_at_full_rate_toward_center_outside_the_ramp(self) -> None:
        self.controller.submit(CenterCommand(1.0, 1), 1.0)
        setpoint = self.controller.update(1.0, math.radians(30.0), math.radians(-20.0))
        self.assertAlmostEqual(setpoint.pan_rate_rad_s, -self.center.center_rate_rad_s)
        self.assertAlmostEqual(setpoint.tilt_rate_rad_s, self.center.center_rate_rad_s)
        self.assertIs(self.controller.safety_state, SafetyState.CENTERING)

    def test_slew_ramps_down_inside_the_approach_region(self) -> None:
        self.controller.submit(CenterCommand(1.0, 1), 1.0)
        half_region = self.center.approach_region_rad / 2.0
        setpoint = self.controller.update(1.0, half_region, 0.0)
        self.assertAlmostEqual(setpoint.pan_rate_rad_s, -self.center.center_rate_rad_s / 2.0)

    def test_slew_converges_into_the_deadband_and_latches_zero(self) -> None:
        pan, tilt = math.radians(30.0), math.radians(-20.0)
        self.controller.submit(CenterCommand(1.0, 1), 1.0)
        for step in range(1, 1000):
            now = 1.0 + step * STEP_S
            setpoint = self.controller.update(now, pan, tilt)
            # Perfect rate tracking; the physical response is a GUI checkpoint.
            pan += setpoint.pan_rate_rad_s * STEP_S
            tilt += setpoint.tilt_rate_rad_s * STEP_S
            if self.controller.safety_state is SafetyState.STOPPED:
                break
        else:
            self.fail("center slew did not complete within 8 s of simulation time")
        self.assertLessEqual(abs(pan - self.center.pan_center_rad), self.center.deadband_rad)
        self.assertLessEqual(abs(tilt - self.center.tilt_center_rad), self.center.deadband_rad)
        self.assertEqual(self.controller.diagnostics.count(ev.EVENT_CENTER_COMPLETE), 1)
        # Completion latches zero rate: center is a slew, not a hold, so drift
        # afterwards is not corrected.
        drifted = self.controller.update(now + STEP_S, math.radians(5.0), 0.0)
        self.assertEqual((drifted.pan_rate_rad_s, drifted.tilt_rate_rad_s), (0.0, 0.0))

    def test_never_overshoots_the_center_pose_under_perfect_tracking(self) -> None:
        pan = math.radians(-45.0)
        self.controller.submit(CenterCommand(1.0, 1), 1.0)
        for step in range(1, 1000):
            now = 1.0 + step * STEP_S
            setpoint = self.controller.update(now, pan, 0.0)
            pan += setpoint.pan_rate_rad_s * STEP_S
            self.assertLessEqual(pan, self.center.pan_center_rad + self.center.deadband_rad)
            if self.controller.safety_state is SafetyState.STOPPED:
                break

    def test_a_movement_command_takes_over_from_centering(self) -> None:
        self.controller.submit(CenterCommand(1.0, 1), 1.0)
        self.controller.update(1.0, math.radians(30.0), 0.0)
        self.controller.submit(MovementCommand(1.1, 2, 0.6, 0.0), 1.1)
        setpoint = self.controller.update(1.1, math.radians(30.0), 0.0)
        self.assertAlmostEqual(setpoint.pan_rate_rad_s, 0.6)
        self.assertIs(self.controller.safety_state, SafetyState.ACTIVE)

    def test_center_from_an_already_centered_pose_completes_immediately(self) -> None:
        self.controller.submit(CenterCommand(1.0, 1), 1.0)
        setpoint = self.controller.update(1.0, 0.0, 0.0)
        self.assertEqual((setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s), (0.0, 0.0))
        self.assertIs(self.controller.safety_state, SafetyState.STOPPED)


class LimitPolicyTest(unittest.TestCase):
    def setUp(self) -> None:
        self.controller = build_controller()
        self.control = self.controller.control
        self.region = self.control.limit_approach.approach_region_rad

    def drive(self, pan_rate: float, tilt_rate: float, pan_rad: float, tilt_rad: float, seq: int = 1):
        self.controller.submit(MovementCommand(1.0, seq, pan_rate, tilt_rate), 1.0)
        return self.controller.update(1.0, pan_rad, tilt_rad)

    def test_outward_rate_is_scaled_linearly_inside_the_approach_region(self) -> None:
        position = self.control.tilt_limits.max_rad - self.region / 2.0
        setpoint = self.drive(0.0, 1.0, 0.0, position)
        self.assertAlmostEqual(setpoint.tilt_rate_rad_s, 0.5)

    def test_outward_rate_is_zero_at_the_limit_on_every_axis_end(self) -> None:
        cases = (
            ("pan max", 1.0, 0.0, self.control.pan_limits.max_rad, 0.0),
            ("pan min", -1.0, 0.0, self.control.pan_limits.min_rad, 0.0),
            ("tilt max", 0.0, 1.0, 0.0, self.control.tilt_limits.max_rad),
            ("tilt min", 0.0, -1.0, 0.0, self.control.tilt_limits.min_rad),
        )
        for label, pan_rate, tilt_rate, pan, tilt in cases:
            with self.subTest(label):
                controller = build_controller()
                controller.submit(MovementCommand(1.0, 1, pan_rate, tilt_rate), 1.0)
                setpoint = controller.update(1.0, pan, tilt)
                self.assertEqual(setpoint.pan_rate_rad_s, 0.0)
                self.assertEqual(setpoint.tilt_rate_rad_s, 0.0)

    def test_inward_rate_is_never_restricted_at_a_limit(self) -> None:
        setpoint = self.drive(0.0, -1.0, 0.0, self.control.tilt_limits.max_rad)
        self.assertAlmostEqual(setpoint.tilt_rate_rad_s, -1.0)

    def test_a_joint_pushed_past_its_limit_still_commands_zero_outward(self) -> None:
        beyond = self.control.tilt_limits.max_rad + math.radians(2.0)
        setpoint = self.drive(0.0, 1.0, 0.0, beyond)
        self.assertEqual(setpoint.tilt_rate_rad_s, 0.0)

    def test_limit_clamp_is_logged_on_the_rising_edge_only(self) -> None:
        for step in range(40):
            now = 1.0 + step * STEP_S
            self.controller.submit(MovementCommand(now, step + 1, 0.0, 1.0), now)
            self.controller.update(now, 0.0, self.control.tilt_limits.max_rad)
        self.assertEqual(self.controller.diagnostics.count(ev.EVENT_LIMIT_CLAMPED), 1)

    def test_limit_state_classification(self) -> None:
        limits = self.control.tilt_limits
        cases = (
            (0.0, LimitState.OK),
            (limits.max_rad - self.region / 2.0, LimitState.APPROACH_MAX),
            (limits.max_rad, LimitState.AT_MAX),
            (limits.max_rad + 0.1, LimitState.AT_MAX),
            (limits.min_rad + self.region / 2.0, LimitState.APPROACH_MIN),
            (limits.min_rad, LimitState.AT_MIN),
        )
        for position, expected in cases:
            with self.subTest(position=math.degrees(position)):
                self.assertIs(limit_state_for(position, limits, self.region), expected)

    def test_reported_limit_state_follows_the_measured_position(self) -> None:
        self.drive(0.0, 0.5, 0.0, self.control.tilt_limits.max_rad - self.region / 2.0)
        report = self.controller.report()
        self.assertIs(report.tilt_limit_state, LimitState.APPROACH_MAX)
        self.assertIs(report.pan_limit_state, LimitState.OK)

    def test_shaping_only_ever_reduces_magnitude(self) -> None:
        limits = self.control.pan_limits
        for position_deg in range(-180, 181, 5):
            position = math.radians(position_deg)
            for rate in (-2.0, -0.3, 0.0, 0.3, 2.0):
                shaped = limit_shaped_rate(rate, position, limits, self.region)
                self.assertLessEqual(abs(shaped), abs(rate) + 1e-12)
                self.assertTrue(shaped == 0.0 or math.copysign(1.0, shaped) == math.copysign(1.0, rate))

    def test_a_decaying_rate_is_still_limit_shaped(self) -> None:
        self.controller.submit(MovementCommand(1.0, 1, 0.0, 1.0), 1.0)
        setpoint = self.controller.update(1.25, 0.0, self.control.tilt_limits.max_rad)
        self.assertEqual(setpoint.tilt_rate_rad_s, 0.0)


class ReportAndClockTest(unittest.TestCase):
    def setUp(self) -> None:
        self.controller = build_controller()

    def test_report_carries_every_required_field(self) -> None:
        self.controller.submit(MovementCommand(1.0, 7, 0.25, -0.1), 1.0)
        self.controller.update(1.0, math.radians(10.0), math.radians(-5.0))
        self.controller.update(1.008, math.radians(10.2), math.radians(-5.0))
        report = self.controller.report()
        self.assertAlmostEqual(report.pan_rate_cmd_rad_s, 0.25)
        self.assertAlmostEqual(report.tilt_rate_cmd_rad_s, -0.1)
        self.assertAlmostEqual(report.pan_position_rad, math.radians(10.2))
        self.assertAlmostEqual(report.pan_rate_meas_rad_s,
                               math.radians(0.2) / 0.008, places=6)
        self.assertAlmostEqual(report.tilt_rate_meas_rad_s, 0.0)
        self.assertAlmostEqual(report.command_age_s, 0.008)
        self.assertIs(report.safety_state, SafetyState.ACTIVE)
        self.assertEqual(report.last_accepted_seq, 7)
        self.assertEqual(report.accepted_commands, 1)
        self.assertEqual(report.rejected_commands, 0)

    def test_measured_rate_is_none_before_two_samples(self) -> None:
        self.controller.update(1.0, 0.0, 0.0)
        report = self.controller.report()
        self.assertIsNone(report.pan_rate_meas_rad_s)
        self.assertEqual(report.as_row()["pan_rate_meas_rad_s"], "")

    def test_as_row_is_csv_ready(self) -> None:
        self.controller.update(1.0, 0.0, 0.0)
        row = self.controller.report().as_row()
        self.assertEqual(set(row), set(self.controller.report().FIELDNAMES))
        self.assertEqual(row["safety_state"], SafetyState.STARTUP_ZERO.value)
        self.assertEqual(row["last_accepted_seq"], "")

    def test_simulation_time_must_not_run_backwards(self) -> None:
        self.controller.update(1.0, 0.0, 0.0)
        with self.assertRaises(ValueError) as caught:
            self.controller.update(0.9, 0.0, 0.0)
        self.assertIn("backwards", str(caught.exception))

    def test_non_finite_measured_position_is_refused(self) -> None:
        with self.assertRaises(ValueError):
            self.controller.update(1.0, math.nan, 0.0)



class ScriptedScenarioTest(unittest.TestCase):
    """The scripted source is the deterministic local test function."""

    def setUp(self) -> None:
        self.config = build_config(*documents())

    def timeline(self) -> list[tuple[float, str, tuple]]:
        scenario = ScriptedScenario(self.config)
        emitted = []
        for step in range(int(SCENARIO_DURATION_S / STEP_S)):
            now = step * STEP_S
            for command in scenario.poll(now):
                emitted.append((round(now, 6), type(command).__name__, command.seq))
        return emitted

    def test_two_runs_emit_an_identical_command_stream(self) -> None:
        self.assertEqual(self.timeline(), self.timeline())

    def test_no_commands_before_the_startup_phase_ends(self) -> None:
        emitted = [entry for entry in self.timeline() if entry[0] < 3.0]
        self.assertEqual(emitted, [])

    def test_command_loss_phase_stops_sending(self) -> None:
        loss = [entry for entry in self.timeline() if 9.0 <= entry[0] < 15.0]
        self.assertTrue(loss, "the command-loss phase must drive before it goes quiet")
        self.assertLessEqual(max(entry[0] for entry in loss), 9.0 + 1.5 + STEP_S)

    def test_every_refusal_class_is_injected_and_refused(self) -> None:
        reasons = {RejectReason.NON_FINITE_RATE.value, RejectReason.RATE_OUT_OF_RANGE.value,
                   RejectReason.STALE_SEQ.value, RejectReason.FUTURE_TIMESTAMP.value,
                   RejectReason.NEGATIVE_SEQ.value, RejectReason.UNKNOWN_CAMERA.value,
                   RejectReason.FOV_NOT_A_PRESET.value, RejectReason.FOV_OUT_OF_ENVELOPE.value}
        # The shipped tower carries all three cameras and all of them zoom, so no
        # fixed or absent camera exists to refuse; a fixed camera 3 adds that class.
        for fixed, expected, count in ((False, reasons, 10),
                                       (True, reasons | {RejectReason.CAMERA_NOT_COMMANDABLE.value}, 11)):
            with self.subTest(fixed_camera3=fixed):
                controller = build_controller(fixed_camera3=fixed)
                scenario = ScriptedScenario(controller.acquisition)
                for step in range(int(SCENARIO_DURATION_S / STEP_S)):
                    now = step * STEP_S
                    for command in scenario.poll(now):
                        controller.submit(command, now)
                self.assertEqual(scenario.injected_invalid, count)
                self.assertEqual(controller.rejected_commands, count)
                self.assertEqual(set(controller.rejected_by_reason), expected)


class FakeKeyboard:
    """Returns each queued key once per step, then -1, like the Webots device."""

    def __init__(self, keys: list[int]) -> None:
        self.pending = list(keys)

    def getKey(self) -> int:
        return self.pending.pop(0) if self.pending else -1


class KeyboardSourceTest(unittest.TestCase):
    def setUp(self) -> None:
        self.config = build_config(*documents())

    def source(self, keys: list[int]) -> KeyboardSource:
        return KeyboardSource(FakeKeyboard(keys), self.config)

    def test_arrow_keys_map_to_rates(self) -> None:
        commands = self.source([KeyboardSource.KEY_LEFT, KeyboardSource.KEY_UP]).poll(1.0)
        movement = [c for c in commands if isinstance(c, MovementCommand)]
        self.assertEqual(len(movement), 1)
        self.assertGreater(movement[0].pan_rate_rad_s, 0.0)      # left = +pan
        self.assertLess(movement[0].tilt_rate_rad_s, 0.0)        # up = boresight up

    def test_modifier_bits_do_not_break_the_mapping(self) -> None:
        shifted = KeyboardSource.KEY_RIGHT | (1 << 16)
        movement = [c for c in self.source([shifted]).poll(1.0)
                    if isinstance(c, MovementCommand)]
        self.assertLess(movement[0].pan_rate_rad_s, 0.0)

    def test_releasing_every_key_sends_nothing(self) -> None:
        """Silence, not a zero-rate command: that exercises the real fail-safe."""
        self.assertEqual(self.source([]).poll(1.0), [])

    def test_letters_map_to_center_and_stop(self) -> None:
        self.assertIsInstance(self.source([ord("c")]).poll(1.0)[0], CenterCommand)
        self.assertIsInstance(self.source([ord("S")]).poll(1.0)[0], StopCommand)

    def test_digit_keys_cycle_fov_presets(self) -> None:
        source = self.source([ord("1")])
        first = source.poll(1.0)[0]
        source.keyboard.pending = [ord("1")]
        second = source.poll(1.1)[0]
        self.assertIsInstance(first, FovCommand)
        self.assertEqual(first.camera_id, 1)
        self.assertNotAlmostEqual(first.fov_rad, second.fov_rad)


class SocketSourceTest(unittest.TestCase):
    def test_every_command_form_parses(self) -> None:
        cases = (
            ("MOVE 4 0.3 -0.1", MovementCommand),
            ("STOP 5", StopCommand),
            ("CENTER 6", CenterCommand),
            ("FOV 7 2 40", FovCommand),
        )
        for line, expected in cases:
            with self.subTest(line=line):
                self.assertIsInstance(parse_command_line(line, 2.0), expected)

    def test_reception_timestamp_is_the_controllers_not_the_senders(self) -> None:
        command = parse_command_line("MOVE 4 0.3 -0.1", 2.5)
        self.assertEqual(command.sim_timestamp, 2.5)

    def test_sender_sequence_number_is_honoured_verbatim(self) -> None:
        """A replayed seq must reach the safety layer to be refused there."""
        self.assertEqual(parse_command_line("MOVE 1 0.0 0.0", 2.0).seq, 1)

    def test_fov_is_given_in_degrees_on_the_wire(self) -> None:
        self.assertAlmostEqual(parse_command_line("FOV 7 2 40", 2.0).fov_rad, math.radians(40.0))

    def test_malformed_datagrams_are_rejected(self) -> None:
        for line in ("", "MOVE", "MOVE 4 0.3", "WIGGLE 4", "MOVE four 0.3 -0.1", "FOV 7 2"):
            with self.subTest(line=line):
                with self.assertRaises(SocketParseError):
                    parse_command_line(line, 2.0)

    def test_the_test_socket_is_loopback_only(self) -> None:
        with self.assertRaises(ValueError) as caught:
            LocalSocketSource(host="0.0.0.0")
        self.assertIn("loopback", str(caught.exception))



if __name__ == "__main__":
    unittest.main()
