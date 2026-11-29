'''EO integration controller base: every stream on the network, commands off it.

Not a standalone controller. TowerController (eo_tower_controller) subclasses it
and replaces tracker-command handling, so trackers never command motor rates.
'''

from __future__ import annotations

import csv
import math
import os
import sys
from pathlib import Path
from typing import Any, Final

from controller import Robot

from eo_runtime.host import enable_high_resolution_timer, monotonic_ns as host_monotonic_ns
from eo_runtime.paths import project_root
PROJECT_ROOT: Final = project_root()

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.adapters import AdapterError, CameraFovAdapter, MotorRateAdapter  # noqa: E402
from eo_acquisition.config_loader import ConfigError, load_acquisition_config  # noqa: E402
from eo_acquisition.timing_profiles import (  # noqa: E402
    TimingProfileError,
    load_timing_profile,
    timing_profile_name_from_argv,
)
from eo_acquisition.diagnostics import EVENT_STARTUP  # noqa: E402
from eo_acquisition.discovery import DeviceError, discover_devices  # noqa: E402
from eo_acquisition.producers import build_native_producers  # noqa: E402
from eo_gimbal_control.commands import kind_of  # noqa: E402
from eo_gimbal_control.config import load_control_config  # noqa: E402
from eo_gimbal_control.safety import GimbalCommandController  # noqa: E402
from eo_network import (  # noqa: E402
    NetworkCommandSource,
    NetworkConfigError,
    build_network_outputs,
    load_network_config,
    verify_enum_coverage,
)
from eo_network.backends import BackendError, build_backend  # noqa: E402
from eo_network.senders import SENSOR_GEOMETRY_STREAM, SensorGeometrySample  # noqa: E402
from eo_runtime.geometry import load_tower_geometry  # noqa: E402
from eo_network.protocol import (  # noqa: E402
    ProtocolLoadError,
    describe as describe_protocol,
    load_command_protocol,
    load_telemetry_protocol,
)
from eo_pipeline.emitter import EmitterConfigError, PacedEmitter, load_emitter_config  # noqa: E402
from eo_pipeline.paced_consumer import PacedConsumer  # noqa: E402
from eo_pipeline import (  # noqa: E402
    DataPipeline,
    ThreadSafeDiagnosticLog,
    build_raw_acquisition,
    load_pipeline_config,
)

def _results_dir() -> Path:
    'Where this run writes its evidence.'
    for argument in sys.argv[1:]:
        if argument.startswith("--results-dir="):
            candidate = Path(argument.split("=", 1)[1]).expanduser()
            return candidate if candidate.is_absolute() else PROJECT_ROOT / candidate
    override = os.environ.get("EO_NETWORK_RESULTS_DIR")
    if override:
        candidate = Path(override).expanduser()
        return candidate if candidate.is_absolute() else PROJECT_ROOT / candidate
    return PROJECT_ROOT / "outputs" / "direct" / "operator"


RESULTS_DIR: Final = _results_dir()
DEFAULT_DURATION_S: Final = 60.0
GIMBAL_STATE_STREAM: Final = "gimbal_state"
WHEEL_NAMES: Final = (
    "front left wheel", "front right wheel", "back left wheel", "back right wheel",
)
#: Sensor streams produced by `eo_acquisition`. `gimbal_state` is produced by the

SENSOR_STREAMS: Final = (
    dt.STREAM_CAM1, dt.STREAM_CAM2, dt.STREAM_CAM3,
    dt.STREAM_PAYLOAD_IMU, dt.STREAM_VEHICLE_IMU, dt.STREAM_PAN_TILT, dt.STREAM_LRF,
)
STEP_FIELDS: Final = (
    "sim_time_s", "controller_work_ms", "wall_interval_ms",
    "commands_polled", "commands_accepted", "commands_rejected",
)


def _duration_from_env_or_world(robot: Robot) -> float:
    """Prefer an explicit environment override, then a world-local duration."""
    raw = os.environ.get("EO_NETWORK_DURATION_S")
    source = "EO_NETWORK_DURATION_S"
    if raw is None:
        raw = robot.getCustomData().strip()
        source = "the Robot customData duration"
        if not raw:
            return DEFAULT_DURATION_S
    try:
        value = float(raw)
    except ValueError as error:
        raise RuntimeError(f"{source} must be numeric, got {raw!r}.") from error
    if not math.isfinite(value) or value <= 0.0:
        raise RuntimeError(f"{source} must be a finite positive number of seconds.")
    return value


class SensorNetworkController(Robot):
    """One run with every stream on the wire and commands arriving from it."""

    def __init__(self) -> None:
        super().__init__()
        self.time_step_ms = int(self.getBasicTimeStep())
        self.duration_s = _duration_from_env_or_world(self)
        self.drive = os.environ.get("EO_NETWORK_DRIVE", "0").strip() == "1"

        # -- configuration, all validated before a socket is opened ----------
        try:
            selected_profile = timing_profile_name_from_argv(sys.argv[1:])
            self.timing_profile = load_timing_profile(PROJECT_ROOT, selected_profile)
            self.acquisition = load_acquisition_config(PROJECT_ROOT, self.timing_profile.name)
            self.pipeline_config = load_pipeline_config(PROJECT_ROOT)
            self.emitter_config = load_emitter_config(
                PROJECT_ROOT, self.time_step_ms * 1_000_000,
                latency_steps=self.timing_profile.emitter_latency_steps,
                min_spacing_ms=self.timing_profile.emitter_min_spacing_ms)
            self.control = load_control_config(PROJECT_ROOT, self.acquisition)
            self.network = load_network_config(PROJECT_ROOT, self.acquisition.cameras)
            # The tower structure the launcher wrote into the world, from the same files.
            self.geometry = load_tower_geometry(PROJECT_ROOT)
        except (ConfigError, TimingProfileError, NetworkConfigError, EmitterConfigError, ValueError) as error:
            raise RuntimeError(f"EO configuration is invalid: {error}") from error
        # Console printing happens synchronously in DiagnosticLog.record(), including
        # accepted movement commands on the simulation thread.  The network
        # configuration has always owned these settings; honour it here so normal
        # runs retain the complete bounded CSV/counters without putting per-command
        # terminal I/O on the paced critical path.
        self.diagnostics = ThreadSafeDiagnosticLog(
            "network",
            capacity=self.network.diagnostics_capacity,
            echo=self.network.diagnostics_echo,
        )
        if self.time_step_ms != self.acquisition.basic_time_step_ms:
            raise RuntimeError(
                f"World basicTimeStep is {self.time_step_ms} ms but config/simulation.yaml "
                f"declares {self.acquisition.basic_time_step_ms} ms."
            )
        if not self.network.enabled:
            raise RuntimeError(
                "network.enabled is false in config/network.yaml; EO requires it."
            )
        steps = self.network.sensor_geometry_period_s * 1000.0 / self.time_step_ms
        if abs(steps - round(steps)) > 1e-9:
            raise RuntimeError(
                "network.outbound.telemetry.sensor_geometry.period_s must be a whole number "
                f"of {self.time_step_ms} ms simulation steps.")
        self.geometry_period_steps = round(steps)
        # The RTP clock must divide the timing grid exactly or timestamps drift
        # sub-tick over a long run. Checked here, at startup, not assumed.
        self.network.clock.assert_exact_grid(self.time_step_ms, "simulation step")
        for name in dt.CAMERA_NAMES:
            self.network.clock.assert_exact_grid(
                self.acquisition.cameras[name].sampling_period_ms, f"{name} sampling period")

        verify_enum_coverage()

        # The protocol seam (docs/how-to/custom-codecs.md). Loaded here, at startup,
        # so a misnamed or unimportable protocol fails with its configuration key
        # named, rather than as a send error thirty seconds into a run.
        # The environment overrides exist so a protocol can be exercised without
        # committing a configuration that points at it — the same reason
        # EO_NETWORK_BACKEND exists below.
        telemetry_name = (os.environ.get("EO_NETWORK_PROTOCOL", "").strip()
                          or self.network.protocol)
        command_name = (os.environ.get("EO_NETWORK_COMMAND_PROTOCOL", "").strip()
                        or self.network.command_protocol)
        try:
            self.telemetry_protocol = load_telemetry_protocol(telemetry_name)
            self.command_protocol = load_command_protocol(command_name)
        except ProtocolLoadError as error:
            raise RuntimeError(f"EO protocol selection failed: {error}") from error
        self.diagnostics.record(
            0.0, "network", EVENT_STARTUP,
            f"telemetry protocol {telemetry_name!r}: "
            f"{describe_protocol(self.telemetry_protocol)}; "
            f"command protocol {command_name!r}: "
            f"{describe_protocol(self.command_protocol)}")

        try:
            self.registry = discover_devices(self, self.acquisition, self.diagnostics)
        except DeviceError as error:
            raise RuntimeError(f"EO device discovery failed: {error}") from error

        self.producers = build_raw_acquisition(
            self.registry, self.acquisition, self.diagnostics,
            build_native_producers(self.registry, self.acquisition, self.diagnostics))
        self.rate_adapter = MotorRateAdapter(
            self.registry.get(dt.PAN_MOTOR), self.registry.get(dt.TILT_MOTOR),
            self.acquisition, self.diagnostics)
        self.fov_adapter = CameraFovAdapter(
            {name: self.registry.camera(name) for name in dt.CAMERA_NAMES},
            self.acquisition, self.diagnostics)
        self.gimbal = GimbalCommandController(self.control, self.acquisition, self.diagnostics)

        # -- the network, opened last so a config error costs no sockets -----
        backend_name = os.environ.get("EO_NETWORK_BACKEND", "").strip() or self.network.backend
        settings = dict(self.network.backend_settings)
        settings.update({
            "path_mtu_bytes": self.network.path_mtu_bytes,
            "send_buffer_bytes": self.network.send_buffer_bytes,
            "receive_buffer_bytes": self.network.receive_buffer_bytes,
            "max_datagram_bytes": self.network.command_channel.max_datagram_bytes,
        })
        try:
            self.backend = build_backend(backend_name, settings)
            self.outputs = build_network_outputs(
                self.backend, self.network,
                {name: self.fov_adapter.active_fov_rad(name) for name in dt.CAMERA_NAMES},
                self.diagnostics, self.telemetry_protocol)
            self.command_source = self._make_command_source(
                self.backend.open_datagram_receiver(
                    self.network.command_channel.bind_host,
                    self.network.command_channel.port,
                    self.network.command_channel.receive_timeout_ms),
                self.diagnostics,
                queue_capacity=self.network.command_channel.queue_capacity,
                validate_crc=self.network.command_channel.validate_crc,
                command_protocol=self.command_protocol)
        except BackendError as error:
            raise RuntimeError(f"EO network startup failed: {error}") from error

        # -- the pipeline: network senders ARE the consumers -----------------
        self.pipeline = DataPipeline(self.pipeline_config, self.diagnostics)
        self.paced = os.environ.get("EO_SCENE_PACED", "1").strip() != "0"
        self.emitter: PacedEmitter | None = (
            PacedEmitter(self.emitter_config, self._release_batch)
            if self.paced and self.emitter_config.enabled else None)
        for stream, consumer in self._network_consumers(self.outputs.consumers()).items():
            if self.emitter is not None:
                consumer = PacedConsumer(consumer, self.emitter_config.sender_min_spacing_ns)
            self.pipeline.register_consumer(stream, consumer)
        self.emitter_release_times_ns: list[int] = []

        self.wheels = [self._motor(name) for name in WHEEL_NAMES]
        for wheel in self.wheels:
            wheel.setPosition(float("inf"))
            wheel.setVelocity(0.0)

        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        #: eo_debug.tower.TrackingDebugRecorder when --debug-tracking records (tower only).
        self.tracking_debug = None
        from eo_runtime.csv_log import CsvLog
        self.step_file = CsvLog(RESULTS_DIR / "controller_steps.csv", STEP_FIELDS, PROJECT_ROOT)
        self.step_writer = self.step_file
        self.commands_polled = 0
        self.commands_accepted = 0
        self.commands_rejected = 0
        self.closed = False
        self.diagnostics.record(
            0.0, "controller", EVENT_STARTUP,
            f"{self.duration_s:g} s run, timing profile {self.timing_profile.name!r}, "
            f"{self.time_step_ms} ms step, backend "
            f"{backend_name!r}, commands on "
            f"{self.network.command_channel.bind_host}:{self.network.command_channel.port}")

    def _network_consumers(self, consumers: dict[str, Any]) -> dict[str, Any]:
        'Extension seam for scenario-owned consumer instrumentation.'
        return consumers

    def _motor(self, name: str) -> Any:
        device = self.getDevice(name)
        if device is None:
            raise RuntimeError(f"EO requires wheel motor {name!r}.")
        return device

    def _make_command_source(self, *args, **kwargs):
        return NetworkCommandSource(*args, **kwargs)

    def _observe_samples(self, samples) -> None:
        pass

    def _release_batch(self, step_index: int, batch: list[tuple[str, Any]],
                       release_ns: int) -> None:
        """Release one step to the pipeline on the emitter thread."""
        self.emitter_release_times_ns.append(release_ns)
        for stream, sample in batch:
            self.pipeline.publish(stream, sample)

    def _apply_vehicle(self, now: float) -> None:
        'Default scripted wheel drive; EO owns operator drive instead.'
        for wheel in self.wheels:
            wheel.setVelocity(1.5 if self.drive and now < self.duration_s else 0.0)

    def _before_gimbal_update(self, now: float, joint: Any) -> None:
        """Optional scenario control policy using this step's measured joints."""

    # -- per-step work -------------------------------------------------------
    def _apply_commands(self, now: float) -> None:
        """Drain the inbound deque and offer each command to the safety layer.

        The safety layer decides. This loop only counts, so a misbehaving sender
        is visible in the evidence rather than only in the gimbal's motion.
        """
        commands = self.command_source.poll(now)
        self.commands_polled += len(commands)
        for command in commands:
            rejection = self.gimbal.submit(command, now)
            if rejection is None:
                self.commands_accepted += 1
            else:
                self.commands_rejected += 1
                self.diagnostics.record(now, "command_channel", "command_refused",
                                        f"{kind_of(command)}: {rejection}",
                                        seq=getattr(command, "seq", None))

    def _apply_fov(self) -> None:
        """Push accepted FOV selections to the devices, then to the metadata."""
        for selection in self.gimbal.take_pending_fov_selections():
            try:
                self.fov_adapter.apply(selection)
            except AdapterError as error:
                raise RuntimeError(
                    f"EO: the safety layer accepted an FOV selection the device "
                    f"adapter refused: {error}"
                ) from error
            applied = self.fov_adapter.active_fov_rad(selection.camera_name)
            self.gimbal.note_fov_applied(selection.camera_name, applied)
            # The camera metadata stream must report the FOV actually on the
            # device, not the one that was requested. GUI checkpoint 3 compares
            # this number against the zoom visible in the imagery.
            self.outputs.fov.set(selection.camera_name, applied)

    def run(self) -> None:
        enable_high_resolution_timer()  # 1 ms Windows timer for paced workers; no-op elsewhere
        print(f"[network] {self.duration_s:g} s, backend {self.backend.name!r}, "
              f"{len(self.network.video)} video + {len(set(self.network.telemetry) - {'scene_truth'})} telemetry "
              f"streams, commands on {self.network.command_channel.bind_host}:"
              f"{self.network.command_channel.port}")
        self._write_sdp()
        self.pipeline.start()
        self.command_source.start()
        print(f"[network] paced emitter: {self.emitter is not None}", flush=True)
        last_wall_ns: int | None = None
        step_index = 0
        try:
            while self.step(self.time_step_ms) != -1:
                arrival_ns = host_monotonic_ns()
                if self.emitter is not None and step_index == 0:
                    self.emitter.start(arrival_ns, epoch_step_index=step_index)
                now = self.getTime()
                self._apply_vehicle(now)

                # Samples stay on the simulation thread only until this step's
                # bounded, nonblocking hand-off to the paced output emitter.
                samples = self.producers.poll(now)
                self._observe_samples(samples)
                batch = list(samples.items())

                self._apply_commands(now)
                self._apply_fov()

                # 3. The safety layer drives the motors through Webots physics.
                joint = samples.get(dt.STREAM_PAN_TILT)
                if joint is not None:
                    self._before_gimbal_update(now, joint)
                    setpoint = self.gimbal.update(now, joint.pan_rad, joint.tilt_rad)
                    self.rate_adapter.apply(setpoint)
                    # Gimbal state shares this step's scheduled release.
                    report = self.gimbal.report()
                    batch.append((GIMBAL_STATE_STREAM, report))
                    if self.tracking_debug is not None:
                        self.tracking_debug.step(step_index, now, joint, setpoint, report)
                if step_index % self.geometry_period_steps == 0:
                    # Static, so only repeated for clients that start late. An
                    # integer step grid keeps the cadence exact (no float drift).
                    batch.append((SENSOR_GEOMETRY_STREAM, SensorGeometrySample(now, self.geometry)))

                if self.emitter is not None:
                    self.emitter.submit(step_index, batch)
                else:
                    for stream, sample in batch:
                        self.pipeline.publish(stream, sample)
                step_index += 1

                work_ms = (host_monotonic_ns() - arrival_ns) / 1_000_000.0
                self.step_writer.writerow({
                    "sim_time_s": f"{now:.6f}",
                    "controller_work_ms": f"{work_ms:.6f}",
                    "wall_interval_ms": ("" if last_wall_ns is None else
                                         f"{(arrival_ns - last_wall_ns) / 1e6:.6f}"),
                    "commands_polled": self.commands_polled,
                    "commands_accepted": self.commands_accepted,
                    "commands_rejected": self.commands_rejected,
                })
                last_wall_ns = arrival_ns
                if now >= self.duration_s:
                    break
        finally:
            self._shutdown()

    def _write_sdp(self) -> None:
        """Save each camera's SDP so an external receiver can use `--sdp-in`."""
        for stream, text in self.outputs.sdp_documents().items():
            path = RESULTS_DIR / f"{stream}.sdp"
            path.write_text(text, encoding="utf-8")
            print(f"[network]   {stream}: SDP -> {path}")

    def _emitter_summary_lines(self) -> list[str]:
        """Report the measured hand-off spacing after the emitter has stopped."""
        if self.emitter is None:
            return []
        intervals = [b - a for a, b in zip(self.emitter_release_times_ns,
                                             self.emitter_release_times_ns[1:])]
        nominal = self.emitter_config.step_period_ns
        stacked = sum(a > 1.25 * nominal and b < 0.75 * nominal
                      for a, b in zip(intervals, intervals[1:]))
        minimum_ms = min(intervals) / 1_000_000 if intervals else float("nan")
        return [self.emitter.stats.summary(),
                f"paced_emitter_released_batches: {self.emitter.stats.released_batches}",
                f"paced_emitter_released_samples: {self.emitter.stats.released_samples}",
                f"paced_emitter_dropped_batches: {self.emitter.stats.dropped_batches}",
                f"paced_emitter_invalidated: {self.emitter.stats.invalidated}",
                f"paced_emitter_interruption_recoveries: {self.emitter.stats.recoveries}",
                f"paced_emitter_recovery_discarded_batches: "
                f"{self.emitter.stats.recovery_discarded_batches}",
                f"paced_emitter_gave_up: {self.emitter.stats.gave_up}",
                f"paced_emitter_min_release_interval_ms: {minimum_ms:.6f}",
                f"paced_emitter_stacked_pairs: {stacked}"]

    def _shutdown(self) -> None:
        if self.closed:
            return
        self.closed = True
        # Order matters here, and it is easy to get wrong.
        #
        # 1. Stop accepting commands.
        # 2. Drain and stop the consumer workers. `ConsumerWorker.stop()` calls
        #    `consumer.close()`, which closes each sender's transport handles.
        # 3. Read the transport counters BEFORE step 2 destroys the handles they
        #    live in. Reading them afterwards raises "used after close()", which
        #    is exactly what an earlier version of this method did.
        # 4. Only then close the backend. Closing it first would make every
        #    in-flight send fail and report errors that are an artefact of
        #    teardown rather than of the run.
        commands_joined = self.command_source.stop(
            self.pipeline_config.shutdown_join_timeout_s)
        emitter_joined = True
        emitter_error: BaseException | None = None
        if self.emitter is not None:
            try:
                emitter_joined = self.emitter.stop(self.pipeline_config.shutdown_join_timeout_s)
            except BaseException as error:
                emitter_error = error
        transport_stats = self.outputs.stats_lines()
        clean = self.pipeline.shutdown()
        self.outputs.close()
        self.step_file.close()
        tracking_debug = getattr(self, "tracking_debug", None)
        if tracking_debug is not None:
            # After the pipeline: the camera senders no longer append metadata rows.
            tracking_debug.close()

        self.pipeline.write_stats_csv(RESULTS_DIR / "queue_stats.csv")
        self.diagnostics.write_csv(RESULTS_DIR / "diagnostics.csv")
        summary = [
            "EO Ethernet/RTP integration run",
            f"duration_s: {self.duration_s:g}",
            f"timing_profile: {self.timing_profile.name}",
            f"simulation_step_ms: {self.time_step_ms}",
            f"backend: {self.backend.name}",
            f"rtp_clock_rate_hz: {self.network.clock.clock_rate_hz}",
            f"rtp_epoch_policy: {self.network.epoch_policy}",
            f"rtp_payload_type: {self.network.payload_type}",
            f"commands_polled: {self.commands_polled}",
            f"commands_accepted_by_safety_layer: {self.commands_accepted}",
            f"commands_refused_by_safety_layer: {self.commands_rejected}",
            f"inbound_channel: {self.command_source.stats.summary()}",
            f"command_thread_joined_cleanly: {commands_joined}",
            f"pipeline_shutdown_clean: {clean}",
            f"paced_emitter_enabled: {self.emitter is not None}",
            f"paced_emitter_joined_cleanly: {emitter_joined}",
            f"paced_sender_min_spacing_ms: {self.emitter_config.sender_min_spacing_ns / 1_000_000:.3f}",
            *(self._emitter_summary_lines() if self.emitter is not None else []),
            "outbound streams:",
            *transport_stats,
            "pipeline:",
            *(f"  {line}" for line in self.pipeline.report_lines()),
            *self.gimbal.summary_lines(),
            *self.diagnostics.summary_lines(),
        ]
        (RESULTS_DIR / "network_summary.txt").write_text(
            "\n".join(summary) + "\n", encoding="utf-8")
        print("\n".join(summary))
        if not clean:
            raise RuntimeError("EO pipeline shutdown did not join every worker.")
        if emitter_error is not None:
            raise RuntimeError(f"EO paced emitter failed: {emitter_error}") from emitter_error
        # A recovered interruption leaves the run invalidated (reported above and
        # refused by the scorers) but the output kept flowing, so it is not an
        # emitter failure. Running out of recoveries stopped the output: that is.
        if not emitter_joined or (self.emitter is not None and
                                  (self.emitter.stats.dropped_batches or
                                   self.emitter.stats.gave_up)):
            raise RuntimeError("EO paced emitter did not complete cleanly; see network_summary.txt.")

