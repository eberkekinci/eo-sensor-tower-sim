'Independent per-stream sample producers.'

from __future__ import annotations

import zlib
from typing import Any, Callable, Final, Sequence

from . import device_table as dt
from .config_loader import AcquisitionConfig
from .diagnostics import (
    EVENT_DUPLICATE_FRAME,
    EVENT_LRF_OUT_OF_RANGE,
    EVENT_MISSED_UPDATE,
    DiagnosticLog,
)
from .imaging import bgra_to_gray8
from .samples import (
    GrayscaleFrame,
    ImuSample,
    LrfSample,
    PanTiltState,
    Provenance,
    RgbFrame,
    SampleMeta,
)

# A due time is met when simulation time reaches it within this fraction of one
# simulation step. Webots timestamps are quantised to the step, and floating
# point accumulation of a 0.04 s period must not push an update into the next
# step.
DUE_TOLERANCE_FRACTION: Final = 0.5


class ProducerError(RuntimeError):
    """Raised when a producer observes an impossible timing or device result."""


class PeriodicProducer:
    """Base class: due-time detection, sequence numbering, timestamp discipline."""

    def __init__(self, stream: str, period_s: float, time_step_s: float,
                 diagnostics: DiagnosticLog) -> None:
        if period_s <= 0.0 or time_step_s <= 0.0:
            raise ProducerError(
                f"{stream}: sampling period and simulation step must be positive, got "
                f"{period_s} s and {time_step_s} s."
            )
        self.stream = stream
        self.period_s = period_s
        self.time_step_s = time_step_s
        self.diagnostics = diagnostics
        self._tolerance_s = time_step_s * DUE_TOLERANCE_FRACTION
        # Webots publishes the first update of a device enabled at period P one
        # full period after enabling, so the first sample is due at t = P.
        self._next_due_s = period_s
        self._seq = 0
        self._last_sim_time_s: float | None = None
        self._last_poll_s: float | None = None

    @property
    def seq(self) -> int:
        """Number of samples emitted so far; also the next sequence number."""
        return self._seq

    def is_due(self, now_s: float) -> bool:
        return now_s >= self._next_due_s - self._tolerance_s

    def poll(self, now_s: float) -> Any | None:
        """Emit one sample if this stream's update is due, otherwise `None`.

        Polling the same simulation time twice is legal and yields nothing the
        second time: a stream is emitted once per update, never once per call.
        Simulation time going backwards is not legal and is refused.
        """
        if self._last_poll_s is not None and now_s < self._last_poll_s:
            raise ProducerError(
                f"{self.stream}: simulation time went backwards "
                f"({self._last_poll_s} -> {now_s}); the Webots clock is monotonic."
            )
        self._last_poll_s = now_s
        if not self.is_due(now_s):
            return None
        if self._last_sim_time_s is not None and now_s <= self._last_sim_time_s:
            raise ProducerError(
                f"{self.stream}: a second sample fell due at simulation time {now_s}, which was "
                f"already stamped; sample timestamps must be strictly increasing."
            )
        meta = SampleMeta(self.stream, self._seq, now_s, Provenance.NATIVE)
        sample = self._acquire(meta)
        self._seq += 1
        self._last_sim_time_s = now_s
        self._advance_due(now_s)
        return sample

    def _advance_due(self, now_s: float) -> None:
        """Step the absolute due time; resynchronise and report a skipped update.

        Due times are absolute multiples of the period so a late poll shortens
        the next interval instead of shifting the whole schedule.
        """
        missed = 0
        self._next_due_s += self.period_s
        while now_s >= self._next_due_s - self._tolerance_s:
            missed += 1
            self._next_due_s += self.period_s
        if missed:
            self.diagnostics.record(
                now_s, self.stream, EVENT_MISSED_UPDATE,
                f"{missed} update(s) of {self.period_s * 1000.0:.1f} ms were not polled before "
                f"simulation time {now_s:.6f} s",
                seq=self._seq - 1,
            )

    def _acquire(self, meta: SampleMeta) -> Any:  # pragma: no cover - abstract
        raise NotImplementedError


class CameraProducer(PeriodicProducer):
    """One camera stream: RGB passthrough, or application-level grayscale.

    `Camera.getImage()` in the R2025a Python binding returns a fresh immutable
    `bytes` copy of the frame, so the frame this producer stores stays valid
    after the next simulation step. It is treated as read-only regardless.
    """

    def __init__(self, name: str, camera: Any, config: AcquisitionConfig,
                 time_step_s: float, diagnostics: DiagnosticLog) -> None:
        camera_config = config.cameras[name]
        super().__init__(name, camera_config.sampling_period_ms / 1000.0, time_step_s, diagnostics)
        self.camera = camera
        self.camera_config = camera_config
        self.width_px = camera_config.width_px
        self.height_px = camera_config.height_px
        self._last_crc32: int | None = None
        self.duplicate_frames = 0

    def _acquire(self, meta: SampleMeta) -> RgbFrame | GrayscaleFrame:
        buffer = self.camera.getImage()
        if buffer is None:
            raise ProducerError(
                f"{self.stream}: getImage() returned no buffer at simulation time "
                f"{meta.sim_time_s:.6f} s; the camera is not enabled or not yet rendered."
            )
        # An identical checksum on consecutive updates means the renderer did
        # not produce a new frame; it is diagnostic evidence, not a fatal error.
        crc = zlib.crc32(buffer)
        if self._last_crc32 is not None and crc == self._last_crc32:
            self.duplicate_frames += 1
            self.diagnostics.record(
                meta.sim_time_s, self.stream, EVENT_DUPLICATE_FRAME,
                f"frame checksum repeated ({crc:#010x})", seq=meta.seq,
            )
        self._last_crc32 = crc
        if self.camera_config.produces_grayscale:
            return GrayscaleFrame(
                meta=meta, width_px=self.width_px, height_px=self.height_px,
                data=bgra_to_gray8(buffer, self.width_px, self.height_px),
            )
        return RgbFrame(
            meta=meta, width_px=self.width_px, height_px=self.height_px, data=bytes(buffer),
        )


class FullImuProducer(PeriodicProducer):
    """A full IMU (InertialUnit + Gyro + Accelerometer) as one 125 Hz stream."""

    def __init__(self, stream: str, inertial: Any, gyro: Any, accel: Any,
                 period_ms: int, time_step_s: float, diagnostics: DiagnosticLog) -> None:
        super().__init__(stream, period_ms / 1000.0, time_step_s, diagnostics)
        self.inertial = inertial
        self.gyro = gyro
        self.accel = accel

    def _acquire(self, meta: SampleMeta) -> ImuSample:
        return ImuSample(
            meta=meta,
            roll_pitch_yaw_rad=tuple(self.inertial.getRollPitchYaw()),
            angular_rate_rad_s=tuple(self.gyro.getValues()),
            linear_acceleration_m_s2=tuple(self.accel.getValues()),
        )


class LrfProducer(PeriodicProducer):
    """Scalar laser rangefinder stream."""

    def __init__(self, sensor: Any, config: AcquisitionConfig,
                 time_step_s: float, diagnostics: DiagnosticLog) -> None:
        super().__init__(dt.STREAM_LRF, config.lrf.sampling_period_ms / 1000.0,
                         time_step_s, diagnostics)
        self.sensor = sensor
        self.lrf_config = config.lrf
        self.out_of_range_samples = 0

    def _acquire(self, meta: SampleMeta) -> LrfSample:
        range_m = float(self.sensor.getValue())
        in_range = self.lrf_config.min_range_m <= range_m <= self.lrf_config.max_range_m
        if not in_range:
            self.out_of_range_samples += 1
            self.diagnostics.record(
                meta.sim_time_s, self.stream, EVENT_LRF_OUT_OF_RANGE,
                f"{range_m:.6f} m is outside the configured "
                f"[{self.lrf_config.min_range_m}, {self.lrf_config.max_range_m}] m envelope",
                seq=meta.seq,
            )
        return LrfSample(meta=meta, range_m=range_m, in_configured_range=in_range)


class PanTiltStateProducer(PeriodicProducer):
    """Pan and tilt joint feedback read together as one 125 Hz state stream."""

    def __init__(self, pan_sensor: Any, tilt_sensor: Any, config: AcquisitionConfig,
                 time_step_s: float, diagnostics: DiagnosticLog) -> None:
        super().__init__(dt.STREAM_PAN_TILT, config.joint_state.sampling_period_ms / 1000.0,
                         time_step_s, diagnostics)
        self.pan_sensor = pan_sensor
        self.tilt_sensor = tilt_sensor

    def _acquire(self, meta: SampleMeta) -> PanTiltState:
        return PanTiltState(
            meta=meta,
            pan_rad=float(self.pan_sensor.getValue()),
            tilt_rad=float(self.tilt_sensor.getValue()),
        )


class AcquisitionSet:
    """The complete set of native producers, polled independently each step."""

    def __init__(self, producers: Sequence[PeriodicProducer]) -> None:
        streams = [producer.stream for producer in producers]
        if len(set(streams)) != len(streams):
            raise ProducerError(f"duplicate producer streams: {streams}")
        self.producers: tuple[PeriodicProducer, ...] = tuple(producers)
        self.by_stream = {producer.stream: producer for producer in self.producers}

    def poll(self, now_s: float) -> dict[str, Any]:
        """Poll every producer once. Returns only the streams that produced a sample."""
        samples: dict[str, Any] = {}
        for producer in self.producers:
            sample = producer.poll(now_s)
            if sample is not None:
                samples[producer.stream] = sample
        return samples

    def sequence_counts(self) -> dict[str, int]:
        return {producer.stream: producer.seq for producer in self.producers}


def with_stream_prefix(acquisition: AcquisitionSet, prefix: str) -> AcquisitionSet:
    """`acquisition` with its tower streams keyed `dt.tower_stream(stream, prefix)`."""
    for producer in acquisition.producers:
        producer.stream = dt.tower_stream(producer.stream, prefix)
    return AcquisitionSet(acquisition.producers)


def build_native_producers(registry: Any, config: AcquisitionConfig,
                           diagnostics: DiagnosticLog) -> AcquisitionSet:
    """Construct one producer per native stream whose devices the registry holds.

    A tower's registry yields its cameras, payload IMU, LRF and joint state; the
    vehicle's yields the vehicle IMU; a whole-table registry yields all of them.
    """
    time_step_s = config.basic_time_step_ms / 1000.0
    held = getattr(registry, "has", lambda name: True)
    producers: list[PeriodicProducer] = [
        CameraProducer(name, registry.camera(name), config, time_step_s, diagnostics)
        for name in config.cameras if held(name)
    ]
    for imu_config in (config.payload_imu, config.vehicle_imu):
        if not held(imu_config.inertial_name):
            continue
        producers.append(FullImuProducer(
            imu_config.stream,
            registry.get(imu_config.inertial_name),
            registry.get(imu_config.gyro_name),
            registry.get(imu_config.accel_name),
            imu_config.sampling_period_ms, time_step_s, diagnostics,
        ))
    if held(config.lrf.name):
        producers.append(LrfProducer(registry.get(config.lrf.name), config, time_step_s, diagnostics))
    if held(config.joint_state.pan_sensor_name):
        producers.append(PanTiltStateProducer(
            registry.get(config.joint_state.pan_sensor_name),
            registry.get(config.joint_state.tilt_sensor_name),
            config, time_step_s, diagnostics,
        ))
    return AcquisitionSet(producers)
