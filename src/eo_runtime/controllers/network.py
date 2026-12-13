'''EO integration controller base: the vehicle level of every run.

Not a standalone controller. TowerController (eo_tower_controller) subclasses it
and builds one `TowerRuntime` per tower (`_make_tower`); this class owns what the
vehicle has once: timing, the step loop, pipeline and emitter, wheels, the
vehicle IMU, sensor geometry and the run-level logs.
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
from eo_acquisition.config_loader import (  # noqa: E402
    ConfigError, carried_cameras, load_layout, load_tower_acquisitions)
from eo_acquisition.timing_profiles import (  # noqa: E402
    TimingProfileError,
    load_timing_profile,
    timing_profile_name_from_argv,
)
from eo_acquisition.diagnostics import EVENT_STARTUP  # noqa: E402
from eo_acquisition.discovery import DeviceError, discover_devices  # noqa: E402
from eo_acquisition.producers import AcquisitionSet, build_native_producers, with_stream_prefix  # noqa: E402
from eo_gimbal_control.config import load_control_config  # noqa: E402
from eo_network import (  # noqa: E402
    NetworkConfigError,
    build_network_outputs,
    load_network_config,
    verify_enum_coverage,
)
from eo_network.config import TOWER_TELEMETRY_STREAMS, port_table  # noqa: E402
from eo_network.backends import BackendError, build_backend  # noqa: E402
from eo_network.senders import SENSOR_GEOMETRY_STREAM, SensorGeometrySample  # noqa: E402
from eo_runtime.geometry import load_tower_geometry, tower_geometries  # noqa: E402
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
from eo_pipeline.config import for_cameras, for_towers  # noqa: E402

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
WHEEL_NAMES: Final = (
    "front left wheel", "front right wheel", "back left wheel", "back right wheel",
)
STEP_FIELDS: Final = (
    "sim_time_s", "controller_work_ms", "wall_interval_ms",
    "commands_polled", "commands_accepted", "commands_rejected",
)
#: Per copied tower, as "<tower>_<field>" after STEP_FIELDS.
TOWER_STEP_FIELDS: Final = ("commands_polled", "commands_accepted", "commands_rejected")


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

        # -- configuration, all validated before a socket is opened ----------
        try:
            selected_profile = timing_profile_name_from_argv(sys.argv[1:])
            self.timing_profile = load_timing_profile(PROJECT_ROOT, selected_profile)
            self.layout = load_layout(PROJECT_ROOT)
            # One acquisition and policy configuration per tower; the first tower's
            # also answers vehicle-wide questions (step, vehicle IMU, timing grid).
            self.tower_acquisitions = load_tower_acquisitions(PROJECT_ROOT, self.timing_profile.name)
            self.acquisition = self.tower_acquisitions[self.layout.towers[0].name]
            self.pipeline_config = load_pipeline_config(PROJECT_ROOT)
            self.emitter_config = load_emitter_config(
                PROJECT_ROOT, self.time_step_ms * 1_000_000,
                latency_steps=self.timing_profile.emitter_latency_steps,
                min_spacing_ms=self.timing_profile.emitter_min_spacing_ms)
            self.tower_controls = {
                name: load_control_config(PROJECT_ROOT, acquisition, name)
                for name, acquisition in self.tower_acquisitions.items()}
            self.cameras = carried_cameras(self.tower_acquisitions)
            self.network = load_network_config(PROJECT_ROOT, self.cameras)
            self.pipeline_config = for_towers(
                for_cameras(self.pipeline_config, self.cameras),
                [spec.device_prefix for spec in self.layout.towers[1:]], TOWER_TELEMETRY_STREAMS)
            # operator_base_port: port block 0's OP1 port, set by the subclass first.
            self.ports = port_table(self.network, tuple(spec.port_block for spec in self.layout.towers),
                                    self.operator_base_port)
            # The tower structure the launcher wrote into the world, from the same files.
            self.geometry = load_tower_geometry(PROJECT_ROOT)
            # What each tower's port block publishes: its own tree, layout order.
            trees = tower_geometries(PROJECT_ROOT)
            self.geometry_trees = tuple(trees[spec.name] for spec in self.layout.towers)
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
                "network.outbound.telemetry.vehicle.sensor_geometry.period_s must be a whole number "
                f"of {self.time_step_ms} ms simulation steps.")
        self.geometry_period_steps = round(steps)
        # The RTP clock must divide the timing grid exactly or timestamps drift
        # sub-tick over a long run. Checked here, at startup, not assumed.
        self.network.clock.assert_exact_grid(self.time_step_ms, "simulation step")
        for name, camera in self.cameras.items():
            self.network.clock.assert_exact_grid(camera.sampling_period_ms, f"{name} sampling period")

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

        # Vehicle devices first, then each tower's slice of the device table.
        try:
            self.vehicle_registry = discover_devices(
                self, self.acquisition, self.diagnostics, entries=dt.VEHICLE_DEVICES)
            self.registries = {
                spec.name: discover_devices(
                    self, self.tower_acquisitions[spec.name], self.diagnostics,
                    entries=dt.tower_devices(self.tower_acquisitions[spec.name].cameras,
                                             spec.device_prefix),
                    prefix=spec.device_prefix)
                for spec in self.layout.towers}
        except DeviceError as error:
            raise RuntimeError(f"EO device discovery failed: {error}") from error

        # One acquisition set polled once per step: the vehicle IMU, then each tower's
        # streams; a copied tower's are keyed "<tower>/<stream>" (dt.tower_stream).
        producers = list(build_native_producers(
            self.vehicle_registry, self.acquisition, self.diagnostics).producers)
        for spec in self.layout.towers:
            registry, acquisition = self.registries[spec.name], self.tower_acquisitions[spec.name]
            producers += with_stream_prefix(build_raw_acquisition(
                registry, acquisition, self.diagnostics,
                build_native_producers(registry, acquisition, self.diagnostics)),
                spec.device_prefix).producers
        self.producers = AcquisitionSet(producers)

        self.wheels = [self._motor(name) for name in WHEEL_NAMES]
        for wheel in self.wheels:
            wheel.setPosition(float("inf"))
            wheel.setVelocity(0.0)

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
            # Layout order; the first tower's operator drives the wheels.
            self.towers = tuple(
                self._make_tower(spec, self.registries[spec.name], self.ports[spec.port_block],
                                 self.wheels if index == 0 else ())
                for index, spec in enumerate(self.layout.towers))
            driver = self.towers[0]
            for tower in self.towers[1:]:
                tower.operator.drive_refusal = (
                    f"{tower.spec.name} does not drive the wheels; send DRIVE to {driver.spec.name}'s "
                    f"OP1 port {driver.ports.operator_port}")
            initial_fov = {name: fov for tower in self.towers
                           for name, fov in tower.initial_fov_rad().items()}
            self.outputs = build_network_outputs(
                self.backend, self.network,
                {name: initial_fov[name] for name in self.network.video},
                self.diagnostics, self.telemetry_protocol,
                tower_telemetry={spec.device_prefix: self.ports[spec.port_block].telemetry
                                 for spec in self.layout.towers[1:]},
                vehicle_copies=[self.ports[spec.port_block].vehicle for spec in self.layout.towers[1:]])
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
        identity = self._status_identity()
        for tower in self.towers:
            tower.attach(outputs=self.outputs, pipeline=self.pipeline,
                         stats_interval_s=self.network.stats_interval_s, status_identity=identity)

        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        from eo_runtime.csv_log import CsvLog
        # The summed counts, then each copied tower's own (none in a single-tower run).
        self.step_fields = STEP_FIELDS + tuple(
            f"{tower.spec.name}_{field}" for tower in self.towers[1:] for field in TOWER_STEP_FIELDS)
        self.step_file = CsvLog(RESULTS_DIR / "controller_steps.csv", self.step_fields, PROJECT_ROOT)
        self.step_writer = self.step_file
        self.closed = False
        self.diagnostics.record(
            0.0, "controller", EVENT_STARTUP,
            f"{self.duration_s:g} s run, timing profile {self.timing_profile.name!r}, "
            f"{self.time_step_ms} ms step, backend "
            f"{backend_name!r}, commands on "
            f"{self.network.command_channel.bind_host}:{self.towers[0].ports.command_port}")

    def _make_tower(self, spec: Any, registry: Any, ports: Any, wheels: Any) -> Any:
        'Build one tower\'s eo_runtime.controllers.tower_runtime.TowerRuntime.'
        raise NotImplementedError

    def _status_identity(self) -> dict:
        'World, build, profile and run directory for the operator status.'
        return {}

    def _network_consumers(self, consumers: dict[str, Any]) -> dict[str, Any]:
        'Extension seam for scenario-owned consumer instrumentation.'
        return consumers

    def _motor(self, name: str) -> Any:
        device = self.getDevice(name)
        if device is None:
            raise RuntimeError(f"EO requires wheel motor {name!r}.")
        return device

    def _release_batch(self, step_index: int, batch: list[tuple[str, Any]],
                       release_ns: int) -> None:
        """Release one step to the pipeline on the emitter thread."""
        self.emitter_release_times_ns.append(release_ns)
        for stream, sample in batch:
            self.pipeline.publish(stream, sample)

    def run(self) -> None:
        enable_high_resolution_timer()  # 1 ms Windows timer for paced workers; no-op elsewhere
        print(f"[network] {self.duration_s:g} s, backend {self.backend.name!r}, "
              f"{len(self.network.video)} video + {len(set(self.network.telemetry) - {'scene_truth'})} telemetry "
              f"streams, commands on {self.network.command_channel.bind_host}:"
              f"{self.towers[0].ports.command_port}")
        self._write_sdp()
        self.pipeline.start()
        for tower in self.towers:
            tower.start()
        print(f"[network] paced emitter: {self.emitter is not None}", flush=True)
        last_wall_ns: int | None = None
        step_index = 0
        towers = self.towers
        try:
            while self.step(self.time_step_ms) != -1:
                arrival_ns = host_monotonic_ns()
                if self.emitter is not None and step_index == 0:
                    self.emitter.start(arrival_ns, epoch_step_index=step_index)
                now = self.getTime()

                # Samples stay on the simulation thread only until this step's
                # bounded, nonblocking hand-off to the paced output emitter.
                samples = self.producers.poll(now)
                batch = list(samples.items())

                # Each tower: inputs, operator and track control, then the safety
                # layer drives its motors through Webots physics.
                polled = accepted = rejected = 0
                copied: dict[str, int] = {}
                for index, tower in enumerate(towers):
                    tower.step(now, step_index, samples, batch)
                    polled += tower.commands_polled
                    accepted += tower.commands_accepted
                    rejected += tower.commands_rejected
                    if index:
                        name = tower.spec.name
                        copied[f"{name}_commands_polled"] = tower.commands_polled
                        copied[f"{name}_commands_accepted"] = tower.commands_accepted
                        copied[f"{name}_commands_rejected"] = tower.commands_rejected
                if step_index % self.geometry_period_steps == 0:
                    # Static, so only repeated for clients that start late. An
                    # integer step grid keeps the cadence exact (no float drift).
                    batch.append((SENSOR_GEOMETRY_STREAM, SensorGeometrySample(
                        now, self.geometry_trees[0], self.geometry_trees[1:])))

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
                    "commands_polled": polled,
                    "commands_accepted": accepted,
                    "commands_rejected": rejected,
                    **copied,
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
        towers = getattr(self, "towers", ())
        for tower in towers:
            tower.stop_motion()
        for tower in towers:
            tower.close_operator(tower.results_dir(RESULTS_DIR), self.getTime())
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
        commands_joined = all([tower.command_source.stop(self.pipeline_config.shutdown_join_timeout_s)
                               for tower in towers])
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
        for tower in towers:
            if tower.tracking_debug is not None:
                # After the pipeline: the camera senders no longer append metadata rows.
                tower.tracking_debug.close()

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
            f"commands_polled: {sum(tower.commands_polled for tower in towers)}",
            f"commands_accepted_by_safety_layer: {sum(tower.commands_accepted for tower in towers)}",
            f"commands_refused_by_safety_layer: {sum(tower.commands_rejected for tower in towers)}",
            *(f"inbound_channel{tower.label}: {tower.command_source.stats.summary()}" for tower in towers),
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
            *(f"{tower.spec.name}: {line}" if tower.label else line
              for tower in towers for line in tower.gimbal.summary_lines()),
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

