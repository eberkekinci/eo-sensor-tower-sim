"""One tower's runtime: its devices, safety layer, operator and track control.

The tower controller (eo_tower_controller) runs one `TowerRuntime` per tower in
config/towers.yaml, in layout order, plus the vehicle-level work (timing, the
step loop, pipeline and emitter, wheels, vehicle IMU, sensor geometry, logs).
This module imports no Webots API: devices arrive in a discovered registry, so
the runtime can be exercised with fakes.
"""
from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from typing import Any, Sequence

from eo_acquisition import device_table as dt
from eo_acquisition.adapters import AdapterError, CameraFovAdapter, FiniteRateFovActuator, MotorRateAdapter
from eo_gimbal_control.safety import GimbalCommandController
from eo_operator.source import OperatorSource
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.motion import GyroPoint
from eo_tracking.source import MeasurementProtocol, TrackingCommandSource

GIMBAL_STATE_STREAM = "gimbal_state"


class TowerRuntime:
    """Everything one tower owns, stepped once per simulation step."""

    def __init__(self, *, spec: Any, acquisition: Any, control: Any, registry: Any, ports: Any,
                 network: Any, backend: Any, diagnostics: Any, operator_config: Any,
                 operator_codec: Any, tracking_config: Any, measurement_codec: Any,
                 command_protocol: Any, step_s: float, wheels: Sequence[Any] = (),
                 operator: Any = None) -> None:
        self.spec = spec
        self.acquisition = acquisition
        self.control = control
        self.registry = registry
        self.ports = ports
        self.diagnostics = diagnostics
        #: The wheels this tower's operator drives: the first tower's, none for the others.
        self.wheels = tuple(wheels)
        #: (camera id, stream) of the cameras this tower carries, in id order.
        self.cameras = tuple((camera.camera_id, name) for name, camera in acquisition.cameras.items())
        #: This tower's stream keys: plain in port block 0, "<tower>/<stream>" after.
        self.payload_stream = dt.tower_stream(dt.STREAM_PAYLOAD_IMU, spec.device_prefix)
        self.joint_stream = dt.tower_stream(dt.STREAM_PAN_TILT, spec.device_prefix)
        self.gimbal_state_stream = dt.tower_stream(GIMBAL_STATE_STREAM, spec.device_prefix)
        #: Appended to run-level summary keys: "" in port block 0, " (<tower>)" after.
        self.label = "" if not spec.device_prefix else f" ({spec.name})"
        #: eo_debug.tower.TrackingDebugRecorder when --debug-tracking records this tower.
        self.tracking_debug = None
        self.commands_polled = self.commands_accepted = self.commands_rejected = 0

        nudge = math.radians(operator_config.nudge_speed_deg_s)
        if nudge > min(acquisition.pan_motor.max_rate_rad_s, acquisition.tilt_motor.max_rate_rad_s):
            raise ValueError(f"tower {spec.name!r}: operator nudge speed exceeds the gimbal rate envelope")
        self.operator_config = replace(operator_config, port=ports.operator_port)

        self.rate_adapter = MotorRateAdapter(registry.get(dt.PAN_MOTOR), registry.get(dt.TILT_MOTOR),
                                             acquisition, diagnostics)
        self.fov_adapter = CameraFovAdapter({name: registry.camera(name) for name in acquisition.cameras},
                                            acquisition, diagnostics)
        self.gimbal = GimbalCommandController(control, acquisition, diagnostics)
        self.fov_actuator = FiniteRateFovActuator(
            self.fov_adapter, math.radians(operator_config.zoom_slew_rate_deg_s), step_s)
        channel = network.command_channel
        # EOM2 measurements plus EOT1 FOV only; EOT1 motion is refused as wrong_profile.
        self.command_source = TrackingCommandSource(
            backend.open_datagram_receiver(channel.bind_host, ports.command_port,
                                           channel.receive_timeout_ms),
            diagnostics, queue_capacity=channel.queue_capacity, validate_crc=channel.validate_crc,
            command_protocol=MeasurementProtocol(command_protocol, measurement_codec),
            stream=spec.device_prefix + "command_channel")
        self.operator = operator if operator is not None else TrackingOperatorControl(
            self.operator_config, self.gimbal, acquisition, control, tracking_config=tracking_config)
        # A mode barrier must consume the complete bounded tracker batch,
        # not leave pre-switch packets to become fresh on the next step.
        self.command_source.max_commands_per_step = channel.queue_capacity
        self.operator_source = OperatorSource(self.operator_config, operator_codec)
        self.status_endpoints = {
            "manual": f"{self.operator_config.bind_host}:{self.operator_config.port}",
            "tracker": f"{channel.bind_host}:{ports.command_port}",
        }
        self.status_identity: dict = {}
        self.fov_registry = None
        self.pipeline = None
        self.outputs = None
        self.stats_interval_s = 1.0
        self._status_health: dict = {}
        self._next_status_health_s = 0.0

    def initial_fov_rad(self) -> dict[str, float]:
        """The FOV each carried camera starts at, as the device reports it."""
        return {name: self.fov_adapter.active_fov_rad(name) for name in self.acquisition.cameras}

    def attach(self, *, outputs: Any, pipeline: Any, stats_interval_s: float,
               status_identity: dict) -> None:
        """Connect the vehicle-level outputs and pipeline once they exist."""
        self.outputs = outputs
        self.fov_registry = outputs.fov
        self.pipeline = pipeline
        self.stats_interval_s = stats_interval_s
        self.status_identity = status_identity

    def start(self) -> None:
        self.operator_source.start()
        self.command_source.start()

    # -- simulation thread -------------------------------------------------------
    def step(self, now: float, step_index: int, samples: dict, batch: list) -> None:
        """This tower's share of one step; appends its gimbal state to `batch`."""
        sample = samples.get(self.payload_stream)
        if sample is not None:
            self.operator.history.append(GyroPoint(sample.meta.seq,
                round(sample.meta.sim_time_s*1e9), sample.angular_rate_rad_s))
        if self.tracking_debug is not None:
            self.tracking_debug.observe_frames(samples)
        self._apply_fov(now)
        joint = samples.get(self.joint_stream)
        if joint is None:
            return
        self._operate(now, joint)
        setpoint = self.gimbal.update(now, joint.pan_rad, joint.tilt_rad)
        self.rate_adapter.apply(setpoint)
        # Gimbal state shares this step's scheduled release.
        report = self.gimbal.report()
        batch.append((self.gimbal_state_stream, report))
        if self.tracking_debug is not None:
            self.tracking_debug.step(step_index, now, joint, setpoint, report)

    def _apply_fov(self, now: float) -> None:
        """Continuously slew to preset endpoints and publish actual FOV."""
        for selection in self.gimbal.take_pending_fov_selections():
            try:
                self.fov_actuator.retarget(selection)
            except AdapterError as error:
                raise RuntimeError(
                    "The operator accepted an FOV target the finite-rate actuator refused: "
                    f"{error}"
                ) from error
            self.diagnostics.record(
                selection.sim_time_s, "operator", "fov_slew_started",
                f"{selection.camera_name} target {math.degrees(selection.fov_rad):.3f} deg")
        for update in self.fov_actuator.step():
            self.gimbal.note_fov_applied(update.camera_name, update.applied_fov_rad)
            self.fov_registry.set(update.camera_name, update.applied_fov_rad)
            if update.complete:
                self.diagnostics.record(
                    now, "operator", "fov_slew_completed",
                    f"{update.camera_name} reached {math.degrees(update.applied_fov_rad):.3f} deg")

    def _operate(self, now: float, joint: Any) -> None:
        """Both input sources together, through the operator and track control."""
        commands = self.command_source.poll(now)
        self.commands_polled += len(commands)
        before = self.operator.stats.copy()
        positions = (joint.pan_rad, joint.tilt_rad)
        left, right = self.operator.step(now, positions, self.operator_source.poll(), commands)
        self.commands_accepted += self.operator.stats["tracker_applied"] - before["tracker_applied"]
        self.commands_rejected += self.operator.stats["rejected"] - before["rejected"]
        for index, wheel in enumerate(self.wheels):
            wheel.setVelocity(left if index in (0, 2) else right)
        self.operator_source.publish_status(self._operator_status(now, positions))

    def _health_status(self, now: float) -> dict:
        """One-Hz counter snapshot; no terminal or disk I/O touches the loop."""
        if now < self._next_status_health_s:
            return self._status_health
        queues = self.pipeline.queue_stats()
        workers = self.pipeline.worker_stats()
        queue_drops = sum(item.dropped_oldest for item in queues.values())
        consumer_errors = sum(item.errors for item in workers.values())
        malformed = (self.command_source.stats.malformed
                     + self.command_source.stats.dropped_overflow
                     + self.operator_source.stats["malformed"]
                     + self.operator_source.stats["dropped_oldest"])
        warning_parts = []
        if queue_drops:
            warning_parts.append(f"{queue_drops} queue drops")
        if consumer_errors:
            warning_parts.append(f"{consumer_errors} consumer errors")
        if malformed:
            warning_parts.append(f"{malformed} malformed/dropped inputs")
        self._status_health = {
            "streams_active": sum(item.running for item in workers.values()),
            "streams_expected": len(workers),
            "queue_drops": queue_drops,
            "consumer_errors": consumer_errors,
            "max_queue_depth": max((item.depth for item in queues.values()), default=0),
            "max_queue_capacity": max((item.capacity for item in queues.values()), default=0),
            "malformed_inputs": malformed,
            "video_frames_sent": sum(item.frames_sent
                                     for item in self.outputs.video_senders.values()),
            "telemetry_datagrams_sent": sum(item.sent
                                             for item in self.outputs.telemetry_senders.values()),
            "warning": ", ".join(warning_parts),
        }
        self._next_status_health_s = now + self.stats_interval_s
        return self._status_health

    def _operator_status(self, now: float, positions: tuple[float, float]) -> dict:
        state = self.operator.status(now, positions)
        report = self.gimbal.report()
        actual = self.fov_registry.snapshot()
        requested = {
            str(camera_id): math.degrees(self.operator.fov_targets_rad.get(camera_id, actual[name]))
            for camera_id, name in self.cameras
        }
        state.update({
            "manual_age_s": (None if self.operator.manual_received_s is None else
                             now - self.operator.manual_received_s),
            "active_camera_id": state.get("camera_id"),
            "actual_fov_deg": {str(camera_id): math.degrees(actual[name])
                               for camera_id, name in self.cameras},
            "requested_fov_deg": requested,
            "commanded_rate_deg_s": [
                math.degrees(report.pan_rate_cmd_rad_s),
                math.degrees(report.tilt_rate_cmd_rad_s),
            ],
            "centering": report.safety_state.value == "centering",
            "safety_state": report.safety_state.value,
            "health": self._health_status(now),
            "identity": self.status_identity,
            "endpoints": self.status_endpoints,
        })
        return state

    # -- shutdown ----------------------------------------------------------------
    def stop_motion(self) -> None:
        """Zero this tower's motors and the wheels it drives."""
        for wheel in self.wheels:
            wheel.setVelocity(0.0)
        for motor in (self.rate_adapter.pan_motor, self.rate_adapter.tilt_motor):
            motor.setVelocity(0.0)

    def results_dir(self, run_results: Path) -> Path:
        """Where this tower writes its operator results: the run's operator directory in
        port block 0, its `<tower>/` subdirectory after."""
        return run_results if not self.spec.device_prefix else run_results / self.spec.name

    def close_operator(self, results_dir: Path, now: float) -> None:
        """Close the OP1 input and write the operator results."""
        self.operator_source.close()
        results_dir.mkdir(parents=True, exist_ok=True)
        report = self.gimbal.report()
        (results_dir / "operator_summary.json").write_text(json.dumps({
            "profile": "measurement",
            "scored_acceptance_run": False,
            "operator": dict(self.operator.stats),
            "receiver": dict(self.operator_source.stats),
            "final": self.operator.status(now, (report.pan_position_rad, report.tilt_position_rad)),
        }, indent=2) + "\n", encoding="utf-8")
        (results_dir / "tracking_pid.json").write_text(json.dumps(list(self.operator.rows)),
                                                       encoding="utf-8")
