'EO full sensor streaming with independent manual/tracker authority.'
from __future__ import annotations
import json
import math
import os
import sys
from dataclasses import replace
from pathlib import Path


from eo_runtime.paths import project_root
ROOT = project_root()
import yaml
if "EO_SCENE_RESULTS_DIR" in os.environ:
    sys.argv[:] = [arg for arg in sys.argv if not arg.startswith("--results-dir=")]
    sys.argv.append("--results-dir=" + os.environ["EO_SCENE_RESULTS_DIR"] + "/operator")
if not any(arg.startswith("--results-dir=") for arg in sys.argv[1:]):
    sys.argv.append("--results-dir=outputs/current/operator")
from eo_runtime.controllers.network import SensorNetworkController, RESULTS_DIR
from eo_operator.config import load_operator_config, validate_pan_world
from eo_operator.protocol import load_operator_codec
from eo_operator.source import OperatorSource

from eo_tracking.config import controller_from_environment, load_tracking_config
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.source import TrackingCommandSource, MeasurementProtocol
from eo_tracking.measurement import load_measurement_codec
from eo_tracking.motion import GyroPoint
from eo_runtime.build_policy import installed_commit
from eo_acquisition import device_table as dt
from eo_acquisition.adapters import AdapterError, FiniteRateFovActuator
from eo_debug.tower import tracking_debug_enabled

class TowerController(SensorNetworkController):
    def __init__(self) -> None:
        examples = [arg.split("=", 1)[1] for arg in sys.argv[1:]
                    if arg.startswith("--example=")]
        if len(examples) > 1:
            raise ValueError("Specify --example only once")
        self.example_name = examples[0] if examples else "multi_drone"
        # run_example.py --track-controller selects another controller for this run.
        self.tracking_config = controller_from_environment(load_tracking_config(ROOT))
        cfg = load_operator_config(ROOT)
        self.operator_codec = load_operator_codec(cfg.codec)
        # Trackers send EOM2 measurements (and EOT1 FOV requests) only; they
        # never command motor rates. The tower closes the track loop itself.
        self.measurement_codec = load_measurement_codec(self.tracking_config.measurement_codec)
        validate_pan_world(ROOT, cfg, self.example_name)
        if "EO_MANUAL_PORT" in os.environ:
            port = int(os.environ["EO_MANUAL_PORT"])
            if not 1 <= port <= 65535:
                raise ValueError("EO_MANUAL_PORT must be in 1..65535")
            cfg = replace(cfg, port=port)
        if "EO_MANUAL_DURATION_S" in os.environ:
            os.environ["EO_NETWORK_DURATION_S"] = os.environ["EO_MANUAL_DURATION_S"]
        super().__init__()
        self.fov_actuator = FiniteRateFovActuator(
            self.fov_adapter,
            math.radians(cfg.zoom_slew_rate_deg_s),
            self.time_step_ms / 1000.0,
        )
        self.operator_source = None
        try:
            if cfg.port == self.network.command_channel.port:
                raise ValueError("operator and tracker ports must be different")
            maximum = math.radians(cfg.nudge_speed_deg_s)
            if maximum > min(self.acquisition.pan_motor.max_rate_rad_s,
                             self.acquisition.tilt_motor.max_rate_rad_s):
                raise ValueError("operator nudge speed exceeds the gimbal rate envelope")
            self.operator = TrackingOperatorControl(cfg, self.gimbal, self.acquisition, self.control,
                tracking_config=self.tracking_config)
            # A mode barrier must consume the complete bounded tracker batch,
            # not leave pre-switch packets to become fresh on the next step.
            self.command_source.max_commands_per_step = self.network.command_channel.queue_capacity
            self.operator_source = OperatorSource(cfg, self.operator_codec)
            simulation = yaml.safe_load((ROOT / "config/simulation.yaml").read_text(encoding="utf-8"))[
                "simulation"]
            home = os.environ.get("WEBOTS_HOME")
            actual_commit = installed_commit(Path(home)) if home else "unknown"
            camera_rates = {
                round(1000 / camera.sampling_period_ms, 6)
                for camera in self.acquisition.cameras.values()
            }
            rate = next(iter(camera_rates)) if len(camera_rates) == 1 else "mixed"
            rate_text = f"{rate:g}" if isinstance(rate, float) else rate
            self.status_identity = {
                "world": f"worlds/{self.example_name}.wbt",
                "build": f"{simulation['simulator']} {actual_commit[:12]}",
                "profile": (f"{self.timing_profile.name}: {self.time_step_ms} ms / "
                            f"{rate_text} fps"),
                "run": str(RESULTS_DIR),
            }
            self.status_endpoints = {
                "manual": f"{cfg.bind_host}:{cfg.port}",
                "tracker": (f"{self.network.command_channel.bind_host}:"
                            f"{self.network.command_channel.port}"),
            }
            self._status_health = {}
            self._next_status_health_s = 0.0
            if tracking_debug_enabled():
                self._start_tracking_debug()
        except Exception:
            super()._shutdown()
            raise
        authority = ("automatic acquisition authority" if cfg.automatic_tracker_authority
                     else "explicit M/T authority")
        print(f"[operator] OP1 manual on {cfg.bind_host}:{cfg.port}; "
              f"measurement tracker on {self.network.command_channel.port}; startup MANUAL; "
              f"{authority}; track controller {self.operator.controller_name}", flush=True)

    def _start_tracking_debug(self) -> None:
        """--debug-tracking: attach the recorder; off runs never reach this."""
        from eo_debug import load_logging_bounds
        from eo_debug.tower import DIRECTORY, TrackingDebugRecorder, tower_identity
        capacity, timeout = load_logging_bounds(ROOT)
        identity = tower_identity(operator=self.operator, geometry=self.geometry,
                                  timing_profile=self.timing_profile.name,
                                  step_s=self.time_step_ms / 1000.0,
                                  example=self.example_name, results_dir=RESULTS_DIR)
        self.tracking_debug = TrackingDebugRecorder(
            RESULTS_DIR / DIRECTORY, operator=self.operator, fov_registry=self.outputs.fov,
            identity=identity, capacity=capacity, join_timeout_s=timeout)
        for sender in self.outputs.video_senders.values():
            sender.trace = self.tracking_debug.frame_metadata
        print(f"[operator] tracking debug recording: {RESULTS_DIR / DIRECTORY}", flush=True)

    def _make_command_source(self, *args, **kwargs):
        # EOM2 measurements plus EOT1 FOV only; EOT1 motion is refused as wrong_profile.
        kwargs['command_protocol'] = MeasurementProtocol(
            kwargs['command_protocol'], self.measurement_codec)
        return TrackingCommandSource(*args, **kwargs)

    def _observe_samples(self, samples):
        sample = samples.get(dt.STREAM_PAYLOAD_IMU)
        if sample is not None:
            self.operator.history.append(GyroPoint(sample.meta.seq,
                round(sample.meta.sim_time_s*1e9),sample.angular_rate_rad_s))
        if self.tracking_debug is not None:
            self.tracking_debug.observe_frames(samples)

    def _apply_vehicle(self, now: float) -> None:
        pass  # Set after this step's operator input and joint feedback arrive.

    def _apply_commands(self, now: float) -> None:
        pass  # Both sources are processed together in _before_gimbal_update.

    def _apply_fov(self) -> None:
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
                selection.sim_time_s,
                "operator",
                "fov_slew_started",
                f"{selection.camera_name} target {math.degrees(selection.fov_rad):.3f} deg",
            )
        for update in self.fov_actuator.step():
            self.gimbal.note_fov_applied(update.camera_name, update.applied_fov_rad)
            self.outputs.fov.set(update.camera_name, update.applied_fov_rad)
            if update.complete:
                self.diagnostics.record(
                    self.getTime(),
                    "operator",
                    "fov_slew_completed",
                    f"{update.camera_name} reached "
                    f"{math.degrees(update.applied_fov_rad):.3f} deg",
                )

    def _before_gimbal_update(self, now: float, joint) -> None:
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
        self._next_status_health_s = now + self.network.stats_interval_s
        return self._status_health

    def _operator_status(self, now: float, positions: tuple[float, float]) -> dict:
        state = self.operator.status(now, positions)
        report = self.gimbal.report()
        actual = self.outputs.fov.snapshot()
        requested = {
            str(camera_id): math.degrees(self.operator.fov_targets_rad.get(camera_id,
                actual[name]))
            for camera_id, name in enumerate(dt.CAMERA_NAMES, start=1)
        }
        state.update({
            "manual_age_s": (None if self.operator.manual_received_s is None else
                             now - self.operator.manual_received_s),
            "active_camera_id": state.get("camera_id"),
            "actual_fov_deg": {
                str(camera_id): math.degrees(actual[name])
                for camera_id, name in enumerate(dt.CAMERA_NAMES, start=1)
            },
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

    def run(self) -> None:
        self.operator_source.start()
        try:
            super().run()
        finally:
            self._shutdown()

    def _shutdown(self) -> None:
        if self.closed:
            return
        for wheel in self.wheels:
            wheel.setVelocity(0.0)
        for motor in (self.rate_adapter.pan_motor, self.rate_adapter.tilt_motor):
            motor.setVelocity(0.0)
        if self.operator_source is not None:
            self.operator_source.close()
            (RESULTS_DIR / "operator_summary.json").write_text(json.dumps({
                "profile": "measurement",
                "scored_acceptance_run": False,
                "operator": dict(self.operator.stats),
                "receiver": dict(self.operator_source.stats),
                "final": self.operator.status(self.getTime(),
                    (self.gimbal.report().pan_position_rad, self.gimbal.report().tilt_position_rad)),
            }, indent=2) + "\n", encoding="utf-8")
        if hasattr(self, "operator"):
            (RESULTS_DIR / "tracking_pid.json").write_text(json.dumps(list(self.operator.rows)), encoding="utf-8")
        super()._shutdown()

if __name__ == "__main__":
    TowerController().run()
