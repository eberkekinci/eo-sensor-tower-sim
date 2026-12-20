'Unit tests for the EO acquisition layer.'

from __future__ import annotations

import copy
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.adapters import (  # noqa: E402
    AdapterError,
    CameraFovAdapter,
    FiniteRateFovActuator,
    MotorRateAdapter,
)
from eo_acquisition.config_loader import (  # noqa: E402
    ConfigError,
    build_config,
    load_acquisition_config,
    load_documents,
)
from camera_fixtures import fix_camera  # noqa: E402
from eo_acquisition.diagnostics import (  # noqa: E402
    EVENT_DUPLICATE_FRAME,
    EVENT_INTERPOLATION_UNAVAILABLE,
    EVENT_LRF_OUT_OF_RANGE,
    EVENT_MISSED_UPDATE,
    DiagnosticLog,
)
from eo_acquisition.imaging import (  # noqa: E402
    NUMPY_AVAILABLE,
    ImageFormatError,
    bgra_to_gray8,
    bgra_to_gray8_numpy,
    bgra_to_gray8_python,
    bgra_to_rgb24,
    expected_gray,
    mean_gray,
)
from eo_acquisition.interpolation import PanTiltInterpolator  # noqa: E402
from eo_acquisition.producers import (  # noqa: E402
    AcquisitionSet,
    CameraProducer,
    FullImuProducer,
    LrfProducer,
    PanTiltStateProducer,
    ProducerError,
)
from eo_acquisition.samples import (  # noqa: E402
    GrayscaleFrame,
    InterpolatedPanTiltState,
    PanTiltState,
    Provenance,
    RateSetpoint,
    RgbFrame,
    SampleMeta,
    FovSelection,
)

STEP_S = 0.008


def quiet_log() -> DiagnosticLog:
    return DiagnosticLog("test", echo=False)


def bgra(*pixels: tuple[int, int, int]) -> bytes:
    """Pack (R, G, B) triples into a Webots-order BGRA buffer."""
    buffer = bytearray()
    for red, green, blue in pixels:
        buffer += bytes((blue, green, red, 255))
    return bytes(buffer)


# --------------------------------------------------------------------------
# Fake Webots devices. They implement only the accessors the producers and
# adapters actually call, so a change in what is called shows up as an error.
# --------------------------------------------------------------------------
class FakeCamera:
    def __init__(self, width: int, height: int, buffer: bytes, fov_rad: float,
                 min_fov_rad: float, max_fov_rad: float) -> None:
        self._width, self._height = width, height
        self.buffer = buffer
        self._fov = fov_rad
        self._min_fov, self._max_fov = min_fov_rad, max_fov_rad
        self.set_fov_calls: list[float] = []

    def getWidth(self) -> int: return self._width
    def getHeight(self) -> int: return self._height
    def getImage(self) -> bytes: return self.buffer
    def getFov(self) -> float: return self._fov
    def getMinFov(self) -> float: return self._min_fov
    def getMaxFov(self) -> float: return self._max_fov

    def setFov(self, value: float) -> None:
        self.set_fov_calls.append(value)
        self._fov = max(self._min_fov, min(self._max_fov, value))


class FakeScalarSensor:
    def __init__(self, value: float = 0.0) -> None:
        self.value = value

    def getValue(self) -> float: return self.value


class FakeVectorSensor:
    def __init__(self, values=(0.0, 0.0, 0.0)) -> None:
        self.values = list(values)

    def getValues(self): return self.values
    def getRollPitchYaw(self): return self.values


class FakeMotor:
    def __init__(self) -> None:
        self.position = None
        self.velocity_history: list[float] = []

    def setPosition(self, value: float) -> None: self.position = value
    def setVelocity(self, value: float) -> None: self.velocity_history.append(value)


class ConfigTest(unittest.TestCase):
    """Configuration parsing and startup validation."""

    def setUp(self) -> None:
        self.sensors, self.gimbal, self.simulation = load_documents(ROOT)

    def rebuild(self, mutate):
        sensors = copy.deepcopy(self.sensors)
        gimbal = copy.deepcopy(self.gimbal)
        simulation = copy.deepcopy(self.simulation)
        mutate(sensors, gimbal, simulation)
        return build_config(sensors, gimbal, simulation)

    def test_repository_configuration_is_valid(self) -> None:
        config = load_acquisition_config(ROOT)
        self.assertEqual(config.basic_time_step_ms, 8)
        self.assertEqual(tuple(config.cameras), dt.CAMERA_NAMES)
        for stream, expected_steps in (
            (dt.STREAM_CAM1, 5), (dt.STREAM_CAM2, 5), (dt.STREAM_CAM3, 5),
            (dt.STREAM_PAYLOAD_IMU, 1), (dt.STREAM_VEHICLE_IMU, 1),
            (dt.STREAM_LRF, 5), (dt.STREAM_PAN_TILT, 1),
        ):
            self.assertEqual(config.steps_per_sample(stream), expected_steps, stream)

    def test_baseline_rates_match_requirements(self) -> None:
        config = load_acquisition_config(ROOT)
        self.assertEqual(config.cameras[dt.STREAM_CAM1].sampling_period_ms, 40)   # 25 fps
        self.assertEqual(config.payload_imu.sampling_period_ms, 8)                # 125 Hz
        self.assertEqual(config.vehicle_imu.sampling_period_ms, 8)                # 125 Hz
        self.assertEqual(config.lrf.sampling_period_ms, 40)                       # 25 Hz
        self.assertEqual(config.joint_state.sampling_period_ms, 8)                # 125 Hz

    def test_camera3_zooms_through_its_presets_from_8_degrees(self) -> None:
        camera3 = load_acquisition_config(ROOT).cameras[dt.STREAM_CAM3]
        self.assertTrue(camera3.fov_commandable)
        self.assertEqual([round(math.degrees(p), 9) for p in camera3.fov_presets_rad], [6, 8, 10])
        self.assertAlmostEqual(math.degrees(camera3.initial_fov_rad), 8.0)

    def test_a_fixed_camera_has_no_presets(self) -> None:
        camera3 = self.rebuild(lambda sensors, _g, _s: fix_camera(sensors)).cameras[dt.STREAM_CAM3]
        self.assertFalse(camera3.fov_commandable)
        self.assertEqual(camera3.fov_presets_rad, ())
        self.assertAlmostEqual(math.degrees(camera3.initial_fov_rad), 8.0)

    def test_missing_key_names_the_full_path(self) -> None:
        def mutate(sensors, _gimbal, _simulation):
            del sensors["cameras"]["cam1"]["sampling_period_ms"]
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("cameras.cam1.sampling_period_ms", str(caught.exception))

    def test_sampling_period_must_divide_the_simulation_step(self) -> None:
        def mutate(sensors, _gimbal, simulation):
            sensors["cameras"]["cam1"]["sampling_period_ms"] = 41
            simulation["timing_grid"]["camera_period_ms"] = 41
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("whole multiple", str(caught.exception))

    def test_preset_outside_the_fov_envelope_is_rejected(self) -> None:
        def mutate(sensors, _gimbal, _simulation):
            sensors["cameras"]["cam1"]["fov_horizontal_deg"]["presets"] = [60, 70, 95]
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("outside the configured", str(caught.exception))

    def test_default_fov_must_be_a_preset(self) -> None:
        def mutate(sensors, _gimbal, _simulation):
            sensors["cameras"]["cam2"]["fov_horizontal_deg"]["default"] = 45
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("is not one of its presets", str(caught.exception))

    def test_a_fixed_camera_may_not_declare_presets(self) -> None:
        def mutate(sensors, _gimbal, _simulation):
            fix_camera(sensors)["cameras"]["cam3"]["fov_horizontal_deg"]["presets"] = [8]
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("must not declare presets", str(caught.exception))

    def test_frozen_resolution_is_enforced(self) -> None:
        def mutate(sensors, _gimbal, _simulation):
            sensors["cameras"]["cam1"]["resolution"] = [320, 256]
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("frozen baseline", str(caught.exception))

    def test_rate_range_may_not_exceed_motor_capability(self) -> None:
        def mutate(_sensors, gimbal, _simulation):
            gimbal["gimbal"]["rate_command_range"]["pan_rate_rad_s"] = [-3.0, 3.0]
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("max_velocity_rad_s", str(caught.exception))

    def test_timing_grid_mirror_must_match_sensors_yaml(self) -> None:
        def mutate(_sensors, _gimbal, simulation):
            simulation["timing_grid"]["camera_period_ms"] = 20
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("disagrees with the authoritative", str(caught.exception))

    def test_frozen_device_names_are_enforced(self) -> None:
        def mutate(sensors, _gimbal, _simulation):
            components = sensors["imus"]["payload_imu"]["components"]
            components["payload_imu_imu"] = components.pop("payload_imu_inertial")
        with self.assertRaises(ConfigError) as caught:
            self.rebuild(mutate)
        self.assertIn("frozen names", str(caught.exception))


class GrayscaleTest(unittest.TestCase):
    """Application-level BGRA -> grayscale conversion (Cameras 2 and 3)."""

    def test_known_colours_convert_to_documented_levels(self) -> None:
        buffer = bgra((255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 255), (0, 0, 0))
        self.assertEqual(bgra_to_gray8(buffer, 5, 1), bytes((76, 149, 28, 255, 0)))

    def test_red_is_brighter_than_blue_so_channels_are_not_swapped(self) -> None:
        """The discriminator used for the GUI checkpoint, as a number.

        A swapped-channel (RGBA) reading would make the blue patch the brighter
        of the two while still producing a plausible-looking grayscale image.
        """
        red_gray = bgra_to_gray8(bgra((255, 0, 0)), 1, 1)[0]
        blue_gray = bgra_to_gray8(bgra((0, 0, 255)), 1, 1)[0]
        self.assertEqual((red_gray, blue_gray), (76, 28))
        self.assertGreater(red_gray, blue_gray * 2)

    def test_conversion_reads_the_documented_bgra_offsets(self) -> None:
        # Raw buffer B=10, G=20, R=30: a BGRA reader must weight 30 as red.
        buffer = bytes((10, 20, 30, 255))
        self.assertEqual(bgra_to_gray8(buffer, 1, 1)[0], expected_gray(30, 20, 10))
        self.assertNotEqual(bgra_to_gray8(buffer, 1, 1)[0], expected_gray(10, 20, 30))

    @unittest.skipUnless(NUMPY_AVAILABLE, "numpy is not installed")
    def test_numpy_and_python_paths_are_bit_identical(self) -> None:
        buffer = bytes((index * 7 + 3) % 256 for index in range(64 * 32 * 4))
        self.assertEqual(bgra_to_gray8_numpy(buffer, 64, 32),
                         bgra_to_gray8_python(buffer, 64, 32))

    def test_rgb24_repacking_preserves_channel_identity(self) -> None:
        self.assertEqual(bgra_to_rgb24(bgra((1, 2, 3), (4, 5, 6)), 2, 1),
                         bytes((1, 2, 3, 4, 5, 6)))

    def test_wrong_sized_buffer_is_rejected(self) -> None:
        with self.assertRaises(ImageFormatError):
            bgra_to_gray8(bytes(15), 2, 2)

    def test_mean_gray_over_a_region(self) -> None:
        gray = bytes((0, 255, 0, 255))
        self.assertAlmostEqual(mean_gray(gray, 2, 2, 1, 0, 2, 2), 255.0)


class ProducerCadenceTest(unittest.TestCase):
    """Update detection, sequence counters, and timestamp monotonicity."""

    def setUp(self) -> None:
        self.config = load_acquisition_config(ROOT)
        self.log = quiet_log()

    def camera_producer(self, name: str, buffer: bytes | None = None) -> CameraProducer:
        camera_config = self.config.cameras[name]
        pixels = camera_config.width_px * camera_config.height_px
        camera = FakeCamera(camera_config.width_px, camera_config.height_px,
                            buffer if buffer is not None else bytes(pixels * 4),
                            camera_config.initial_fov_rad,
                            camera_config.min_fov_rad, camera_config.max_fov_rad)
        return CameraProducer(name, camera, self.config, STEP_S, self.log)

    def test_camera_emits_once_per_configured_period_not_every_step(self) -> None:
        producer = self.camera_producer(dt.STREAM_CAM2)
        emitted = [step for step in range(1, 126)
                   if producer.poll(step * STEP_S) is not None]
        # 1 s of 8 ms steps at a 40 ms period = 25 frames, one every 5 steps.
        self.assertEqual(len(emitted), 25)
        self.assertEqual(emitted[:3], [5, 10, 15])

    def test_imu_emits_every_step(self) -> None:
        producer = FullImuProducer(dt.STREAM_PAYLOAD_IMU, FakeVectorSensor(), FakeVectorSensor(),
                                   FakeVectorSensor(), 8, STEP_S, self.log)
        emitted = [producer.poll(step * STEP_S) for step in range(1, 126)]
        self.assertEqual(sum(sample is not None for sample in emitted), 125)

    def test_sequence_numbers_are_dense_and_start_at_zero(self) -> None:
        producer = self.camera_producer(dt.STREAM_CAM3)
        sequences = [sample.meta.seq
                     for sample in (producer.poll(step * STEP_S) for step in range(1, 51))
                     if sample is not None]
        self.assertEqual(sequences, list(range(10)))

    def test_timestamps_are_strictly_increasing_and_simulation_based(self) -> None:
        producer = self.camera_producer(dt.STREAM_CAM1)
        times = [sample.meta.sim_time_s
                 for sample in (producer.poll(step * STEP_S) for step in range(1, 51))
                 if sample is not None]
        self.assertEqual(times, sorted(set(times)))
        self.assertAlmostEqual(times[0], 0.040)
        self.assertAlmostEqual(times[-1] - times[0], 0.360)

    def test_polling_the_same_time_twice_emits_one_sample(self) -> None:
        producer = FullImuProducer(dt.STREAM_VEHICLE_IMU, FakeVectorSensor(), FakeVectorSensor(),
                                   FakeVectorSensor(), 8, STEP_S, self.log)
        self.assertIsNotNone(producer.poll(0.008))
        self.assertIsNone(producer.poll(0.008))
        self.assertEqual(producer.seq, 1)

    def test_simulation_time_going_backwards_is_rejected(self) -> None:
        producer = FullImuProducer(dt.STREAM_VEHICLE_IMU, FakeVectorSensor(), FakeVectorSensor(),
                                   FakeVectorSensor(), 8, STEP_S, self.log)
        producer.poll(0.016)
        with self.assertRaises(ProducerError) as caught:
            producer.poll(0.008)
        self.assertIn("went backwards", str(caught.exception))

    def test_due_times_do_not_drift_over_a_long_run(self) -> None:
        producer = self.camera_producer(dt.STREAM_CAM2)
        count = sum(producer.poll(step * STEP_S) is not None for step in range(1, 12501))
        self.assertEqual(count, 2500)   # 100 s at 25 fps, no accumulated float drift

    def test_a_skipped_poll_is_reported_not_silently_absorbed(self) -> None:
        producer = self.camera_producer(dt.STREAM_CAM2)
        producer.poll(0.040)
        producer.poll(0.120)            # 0.080 s was never polled
        self.assertEqual(self.log.count(EVENT_MISSED_UPDATE), 1)

    def test_camera_produces_the_configured_output_type(self) -> None:
        self.assertIsInstance(self.camera_producer(dt.STREAM_CAM1).poll(0.040), RgbFrame)
        self.assertIsInstance(self.camera_producer(dt.STREAM_CAM2).poll(0.040), GrayscaleFrame)
        self.assertIsInstance(self.camera_producer(dt.STREAM_CAM3).poll(0.040), GrayscaleFrame)

    def test_grayscale_frame_is_one_byte_per_pixel(self) -> None:
        frame = self.camera_producer(dt.STREAM_CAM2).poll(0.040)
        self.assertEqual(len(frame.data), frame.width_px * frame.height_px)

    def test_repeated_frame_content_is_flagged_as_a_duplicate(self) -> None:
        producer = self.camera_producer(dt.STREAM_CAM3)
        producer.poll(0.040)
        producer.poll(0.080)
        self.assertEqual(self.log.count(EVENT_DUPLICATE_FRAME), 1)
        self.assertEqual(producer.duplicate_frames, 1)

    def test_lrf_flags_a_reading_outside_the_configured_envelope(self) -> None:
        sensor = FakeScalarSensor(5000.0)
        producer = LrfProducer(sensor, self.config, STEP_S, self.log)
        sample = producer.poll(0.040)
        self.assertFalse(sample.in_configured_range)
        self.assertEqual(self.log.count(EVENT_LRF_OUT_OF_RANGE), 1)

    def test_pan_tilt_state_reads_both_joints_together(self) -> None:
        producer = PanTiltStateProducer(FakeScalarSensor(0.25), FakeScalarSensor(-0.1),
                                        self.config, STEP_S, self.log)
        sample = producer.poll(0.008)
        self.assertEqual((sample.pan_rad, sample.tilt_rad), (0.25, -0.1))
        self.assertIs(sample.meta.provenance, Provenance.NATIVE)

    def test_streams_advance_independently(self) -> None:
        """A 40 ms stream falling due must not gate or be gated by an 8 ms stream."""
        acquisition = AcquisitionSet([
            self.camera_producer(dt.STREAM_CAM2),
            FullImuProducer(dt.STREAM_PAYLOAD_IMU, FakeVectorSensor(), FakeVectorSensor(),
                            FakeVectorSensor(), 8, STEP_S, self.log),
            PanTiltStateProducer(FakeScalarSensor(), FakeScalarSensor(), self.config,
                                 STEP_S, self.log),
        ])
        for step in range(1, 26):
            produced = acquisition.poll(step * STEP_S)
            self.assertIn(dt.STREAM_PAYLOAD_IMU, produced)
            self.assertEqual(dt.STREAM_CAM2 in produced, step % 5 == 0)
        self.assertEqual(acquisition.sequence_counts(),
                         {dt.STREAM_CAM2: 5, dt.STREAM_PAYLOAD_IMU: 25, dt.STREAM_PAN_TILT: 25})

    def test_duplicate_streams_are_refused(self) -> None:
        with self.assertRaises(ProducerError):
            AcquisitionSet([self.camera_producer(dt.STREAM_CAM1),
                            self.camera_producer(dt.STREAM_CAM1)])


class InterpolationTest(unittest.TestCase):
    """The optional stage must stay distinguishable from measured data."""

    def setUp(self) -> None:
        self.log = quiet_log()
        self.interpolator = PanTiltInterpolator(self.log)

    @staticmethod
    def native(seq: int, time_s: float, pan: float, tilt: float) -> PanTiltState:
        return PanTiltState(SampleMeta(dt.STREAM_PAN_TILT, seq, time_s, Provenance.NATIVE),
                            pan_rad=pan, tilt_rad=tilt)

    def test_interpolated_sample_is_a_distinct_type_stream_and_provenance(self) -> None:
        self.interpolator.push(self.native(0, 0.008, 0.0, 0.0))
        self.interpolator.push(self.native(1, 0.016, 0.2, -0.1))
        sample = self.interpolator.at(0.012)
        self.assertIsInstance(sample, InterpolatedPanTiltState)
        self.assertNotIsInstance(sample, PanTiltState)
        self.assertIs(sample.meta.provenance, Provenance.INTERPOLATED)
        self.assertEqual(sample.meta.stream, dt.STREAM_PAN_TILT_INTERPOLATED)
        self.assertNotEqual(sample.meta.stream, dt.STREAM_PAN_TILT)

    def test_linear_interpolation_and_source_traceability(self) -> None:
        self.interpolator.push(self.native(4, 0.040, 0.0, 1.0))
        self.interpolator.push(self.native(5, 0.048, 0.8, 0.0))
        sample = self.interpolator.at(0.044)
        self.assertAlmostEqual(sample.pan_rad, 0.4)
        self.assertAlmostEqual(sample.tilt_rad, 0.5)
        self.assertAlmostEqual(sample.fraction, 0.5)
        self.assertEqual((sample.from_seq, sample.to_seq), (4, 5))
        self.assertAlmostEqual(sample.source_interval_s, 0.008)

    def test_extrapolation_is_refused_and_logged(self) -> None:
        self.interpolator.push(self.native(0, 0.008, 0.0, 0.0))
        self.interpolator.push(self.native(1, 0.016, 0.2, 0.0))
        self.assertIsNone(self.interpolator.at(0.024))
        self.assertEqual(self.log.count(EVENT_INTERPOLATION_UNAVAILABLE), 1)

    def test_interpolation_before_two_samples_is_refused(self) -> None:
        self.interpolator.push(self.native(0, 0.008, 0.0, 0.0))
        self.assertIsNone(self.interpolator.at(0.008))
        self.assertEqual(self.log.count(EVENT_INTERPOLATION_UNAVAILABLE), 1)

    def test_interpolated_samples_cannot_be_fed_back_in(self) -> None:
        self.interpolator.push(self.native(0, 0.008, 0.0, 0.0))
        self.interpolator.push(self.native(1, 0.016, 0.2, 0.0))
        derived = self.interpolator.at(0.012)
        with self.assertRaises(ValueError):
            self.interpolator.push(derived)

    def test_interpolated_sequence_counter_is_its_own(self) -> None:
        self.interpolator.push(self.native(0, 0.008, 0.0, 0.0))
        self.interpolator.push(self.native(1, 0.016, 0.2, 0.0))
        self.assertEqual(self.interpolator.at(0.010).meta.seq, 0)
        self.assertEqual(self.interpolator.at(0.014).meta.seq, 1)


class MotorRateAdapterTest(unittest.TestCase):
    def setUp(self) -> None:
        self.config = load_acquisition_config(ROOT)
        self.log = quiet_log()
        self.pan, self.tilt = FakeMotor(), FakeMotor()
        self.adapter = MotorRateAdapter(self.pan, self.tilt, self.config, self.log)

    def test_velocity_mode_is_entered_at_construction(self) -> None:
        self.assertEqual(self.pan.position, math.inf)
        self.assertEqual(self.tilt.position, math.inf)
        self.assertEqual(self.pan.velocity_history, [0.0])

    def test_valid_setpoint_reaches_both_motors(self) -> None:
        self.adapter.apply(RateSetpoint(1.0, 0.4, -0.2))
        self.assertEqual(self.pan.velocity_history[-1], 0.4)
        self.assertEqual(self.tilt.velocity_history[-1], -0.2)
        self.assertEqual(self.adapter.applied_setpoints, 1)

    def test_out_of_range_setpoint_is_rejected_not_clamped(self) -> None:
        with self.assertRaises(AdapterError) as caught:
            self.adapter.apply(RateSetpoint(1.0, 5.0, 0.0))
        self.assertIn("rate_command_range", str(caught.exception))
        self.assertEqual(self.pan.velocity_history, [0.0])   # nothing was applied
        self.assertEqual(self.adapter.rejected_setpoints, 1)

    def test_tilt_uses_its_own_narrower_envelope(self) -> None:
        # 1.8 rad/s is legal for pan (2.0944) but not for tilt (1.5708).
        self.adapter.apply(RateSetpoint(1.0, 1.8, 0.0))
        with self.assertRaises(AdapterError):
            self.adapter.apply(RateSetpoint(1.0, 0.0, 1.8))

    def test_non_finite_setpoint_is_refused_at_construction_of_the_setpoint(self) -> None:
        with self.assertRaises(ValueError):
            RateSetpoint(1.0, float("inf"), 0.0)

    def test_zero_rate_is_a_legal_setpoint(self) -> None:
        self.adapter.apply(RateSetpoint(2.0, 0.0, 0.0))
        self.assertEqual((self.pan.velocity_history[-1], self.tilt.velocity_history[-1]), (0.0, 0.0))


class CameraFovAdapterTest(unittest.TestCase):
    def setUp(self) -> None:
        self.config = load_acquisition_config(ROOT)
        self.log = quiet_log()
        self.cameras = {
            name: FakeCamera(camera.width_px, camera.height_px, b"", camera.initial_fov_rad,
                             camera.min_fov_rad, camera.max_fov_rad)
            for name, camera in self.config.cameras.items()
        }
        self.adapter = CameraFovAdapter(self.cameras, self.config, self.log)

    def fixed_camera3_adapter(self) -> CameraFovAdapter:
        sensors, gimbal, simulation = load_documents(ROOT)
        config = build_config(fix_camera(copy.deepcopy(sensors)), gimbal, simulation)
        return CameraFovAdapter(self.cameras, config, self.log)

    def test_every_shipped_camera_is_commandable(self) -> None:
        self.assertEqual(self.adapter.commandable_cameras(),
                         (dt.STREAM_CAM1, dt.STREAM_CAM2, dt.STREAM_CAM3))
        self.assertEqual(self.fixed_camera3_adapter().commandable_cameras(),
                         (dt.STREAM_CAM1, dt.STREAM_CAM2))

    def test_every_configured_preset_is_applied(self) -> None:
        for name in self.adapter.commandable_cameras():
            for preset in self.adapter.presets_rad(name):
                self.adapter.apply(FovSelection(1.0, name, preset))
                self.assertAlmostEqual(self.adapter.active_fov_rad(name), preset)
        self.assertEqual(self.adapter.applied_selections, 9)

    def test_a_fixed_camera3_selection_is_rejected(self) -> None:
        with self.assertRaises(AdapterError) as caught:
            self.fixed_camera3_adapter().apply(FovSelection(1.0, dt.STREAM_CAM3, math.radians(9)))
        self.assertIn("not FOV-commandable", str(caught.exception))
        self.assertEqual(self.cameras[dt.STREAM_CAM3].set_fov_calls, [])

    def test_non_preset_value_inside_the_envelope_is_rejected(self) -> None:
        with self.assertRaises(AdapterError) as caught:
            self.adapter.apply(FovSelection(1.0, dt.STREAM_CAM1, math.radians(65)))
        self.assertIn("not one of its configured presets", str(caught.exception))

    def test_internal_runtime_value_may_traverse_between_presets(self) -> None:
        applied = self.adapter.apply_runtime_value(dt.STREAM_CAM1, math.radians(65))
        self.assertAlmostEqual(applied, math.radians(65))
        self.assertAlmostEqual(self.adapter.active_fov_rad(dt.STREAM_CAM1), math.radians(65))

    def test_internal_runtime_value_cannot_slew_fixed_camera3(self) -> None:
        with self.assertRaisesRegex(AdapterError, "cannot be slewed"):
            self.fixed_camera3_adapter().apply_runtime_value(dt.STREAM_CAM3, math.radians(7))

    def test_finite_rate_actuator_traverses_intermediate_fovs_and_lands_exactly(self) -> None:
        actuator = FiniteRateFovActuator(
            self.adapter, math.radians(10.0), STEP_S)
        actuator.retarget(FovSelection(0.0, dt.STREAM_CAM1, math.radians(60.0)))
        first = actuator.step()[0]
        self.assertAlmostEqual(math.degrees(first.applied_fov_rad), 69.92, places=9)
        self.assertFalse(first.complete)
        for _ in range(124):
            final = actuator.step()[0]
        self.assertAlmostEqual(math.degrees(final.applied_fov_rad), 60.0, places=9)
        self.assertTrue(final.complete)
        self.assertEqual(actuator.targets, {})

    def test_finite_rate_actuator_retargets_smoothly_mid_slew(self) -> None:
        actuator = FiniteRateFovActuator(
            self.adapter, math.radians(10.0), STEP_S)
        actuator.retarget(FovSelection(0.0, dt.STREAM_CAM1, math.radians(60.0)))
        actuator.step()
        actuator.retarget(FovSelection(0.008, dt.STREAM_CAM1, math.radians(80.0)))
        update = actuator.step()[0]
        self.assertAlmostEqual(math.degrees(update.applied_fov_rad), 70.0, places=9)
        self.assertFalse(update.complete)

    def test_value_outside_the_envelope_is_rejected(self) -> None:
        with self.assertRaises(AdapterError) as caught:
            self.adapter.apply(FovSelection(1.0, dt.STREAM_CAM2, math.radians(120)))
        self.assertIn("outside its configured envelope", str(caught.exception))

    def test_unknown_camera_is_rejected(self) -> None:
        with self.assertRaises(AdapterError):
            self.adapter.apply(FovSelection(1.0, "cam4_thermal", math.radians(30)))


class DiagnosticLogTest(unittest.TestCase):
    def test_records_are_bounded_but_counters_are_not(self) -> None:
        log = DiagnosticLog("bounded", capacity=4, echo=False)
        for index in range(10):
            log.record(index * 0.008, dt.STREAM_CAM1, EVENT_DUPLICATE_FRAME, seq=index)
        self.assertEqual(len(log.records), 4)
        self.assertEqual(log.dropped_records, 6)
        self.assertEqual(log.count(EVENT_DUPLICATE_FRAME), 10)

    def test_csv_evidence_round_trips(self) -> None:
        import csv
        import tempfile
        log = quiet_log()
        log.record(0.04, dt.STREAM_LRF, EVENT_LRF_OUT_OF_RANGE, "3000 m", seq=1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "diagnostics.csv"
            log.write_csv(path)
            with path.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.DictReader(handle))
        self.assertEqual(rows[0]["stream"], dt.STREAM_LRF)
        self.assertEqual(rows[0]["seq"], "1")


class DeviceTableTest(unittest.TestCase):
    def test_every_frozen_requirement_device_is_present_exactly_once(self) -> None:
        names = [entry.name for entry in dt.DEVICES]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(len(names), 14)   # docs/reference/requirements.md §4

    def test_stream_membership(self) -> None:
        self.assertEqual([entry.name for entry in dt.devices_for_stream(dt.STREAM_PAN_TILT)],
                         [dt.PAN_POSITION_SENSOR, dt.TILT_POSITION_SENSOR])
        self.assertEqual(dt.devices_for_stream(dt.STREAM_CAM1)[0].node_type, "Camera")

    def test_motors_feed_no_sample_stream(self) -> None:
        self.assertIsNone(dt.entry_for(dt.PAN_MOTOR).stream)

    def test_unknown_name_lists_the_legal_names(self) -> None:
        with self.assertRaises(KeyError) as caught:
            dt.entry_for("pan_motor_2")
        self.assertIn("pan_motor", str(caught.exception))

    def test_interpolated_stream_is_not_a_native_stream(self) -> None:
        self.assertNotIn(dt.STREAM_PAN_TILT_INTERPOLATED, dt.NATIVE_STREAMS)


if __name__ == "__main__":
    unittest.main()
