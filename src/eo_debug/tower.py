"""Tower-side tracking debug recording (`run_example.py --debug-tracking`).

Off by default. When off, the tower holds `tracking_debug = None`, the operator
control holds `debug = None` and each camera sender holds `trace = None`; every
hook is a single `None` check and nothing here is imported.

When on, the hooks only build tuples of values their thread already computed and
`append` them to bounded, lock-free `RecordLog`s (eo_debug.record_log); formatting and file
writes happen on writer threads. Files, under `<tower results>/tracking_debug/`:

- steps.csv           every physics step, after the safety layer's update
- packets.csv         every tracker packet the tower control handled, with outcome
- frames.csv          every camera frame sample, with the FOV applied at capture
- frame_metadata.csv  every camera metadata record, with the FOV as sent (worker)
- run.json            identity at start; recorder statistics added at shutdown

Field meanings: docs/reference/tracking-debug.md.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Mapping, Sequence

from eo_network.rtp_clock import sim_time_ns

from .record_log import RecordLog

ENV_FLAG = "EO_TRACKING_DEBUG"
DIRECTORY = "tracking_debug"


def tracking_debug_enabled(environ: Mapping[str, str] = os.environ) -> bool:
    return environ.get(ENV_FLAG, "0").strip() == "1"


def _events(events: Sequence[Any]) -> str:
    return "|".join(event.name for event in events)


_POS = ".12g"
_RATE = ".9g"
STEP_COLUMNS: tuple[tuple[str, Any], ...] = (
    ("step_index", "d"), ("sim_time_s", ".6f"), ("mode", ""), ("authority_reason", ""),
    ("measurement_seq", "d"), ("measurement_capture_ns", "d"), ("measurement_age_s", ".6f"),
    ("measurement_camera_id", "d"), ("measurement_fov_rad", _POS),
    ("pan_rad", _POS), ("tilt_rad", _POS),
    ("joint_pan_rate_rad_s", _RATE), ("joint_tilt_rate_rad_s", _RATE),
    ("controller_pan_rate_rad_s", _RATE), ("controller_tilt_rate_rad_s", _RATE),
    ("commanded_pan_rate_rad_s", _RATE), ("commanded_tilt_rate_rad_s", _RATE),
    ("measured_pan_rate_rad_s", _RATE), ("measured_tilt_rate_rad_s", _RATE),
    ("gyro_x_rad_s", _RATE), ("gyro_y_rad_s", _RATE), ("gyro_z_rad_s", _RATE),
    ("offset_x_px", ".6g"), ("offset_y_px", ".6g"),
    ("controller_call_ns", "d"), ("reset_events", _events),
)
PACKET_COLUMNS: tuple[tuple[str, Any], ...] = (
    ("received_s", ".6f"), ("kind", ""), ("seq", "d"), ("frame_seq", "d"),
    ("capture_ns", "d"), ("camera_id", "d"), ("fov_rad", _POS),
    ("tracking_valid", "d"), ("feedforward_valid", "d"), ("gyro_enabled", "d"),
    ("error_x_deg", ".9g"), ("error_y_deg", ".9g"),
    ("feedforward_x_deg_s", ".9g"), ("feedforward_y_deg_s", ".9g"),
    ("outcome", ""), ("reason", ""),
)
FRAME_COLUMNS: tuple[tuple[str, Any], ...] = (
    ("camera_id", "d"), ("frame_seq", "d"), ("capture_ns", "d"), ("actual_fov_rad", _POS),
)
FRAME_METADATA_COLUMNS: tuple[tuple[str, Any], ...] = (
    ("camera_id", "d"), ("frame_seq", "d"), ("capture_ns", "d"), ("metadata_fov_rad", _POS),
)
_NO_MEASUREMENT = (None, None, None, None, None)


class ControlTrace:
    """Values TrackingOperatorControl leaves for the recorder during one step.

    Written only on the simulation thread, read by `TrackingDebugRecorder.step`
    at the end of the same step, then cleared.
    """

    __slots__ = ("recorder", "joint_rates", "output", "call_ns", "resets", "diagnostics")

    def __init__(self, recorder: "TrackingDebugRecorder") -> None:
        self.recorder = recorder
        self.joint_rates = (None, None)
        self.clear()

    def clear(self) -> None:
        self.output = None
        self.call_ns = None
        self.resets = None
        self.diagnostics = None

    def reset(self, event: Any) -> None:
        if self.resets is None:
            self.resets = [event]
        else:
            self.resets.append(event)

    def packet(self, now: float, command: Any, outcome: str, reason: str | None) -> None:
        self.recorder.packet(now, command, outcome, reason)


def _columns(columns: Sequence[tuple[str, Any]]) -> tuple[list[str], list[Any]]:
    return [name for name, _ in columns], [spec for _, spec in columns]


class TrackingDebugRecorder:
    def __init__(self, directory: Path, *, operator: Any, fov_registry: Any,
                 identity: Mapping[str, Any], capacity: int, join_timeout_s: float) -> None:
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.operator = operator
        #: (camera id, stream) of the cameras this recorder's tower carries.
        self.cameras = tuple((camera.camera_id, name) for name, camera in operator.acquisition.cameras.items())
        self.fov_registry = fov_registry
        self.diagnostic_fields = tuple(str(name) for name in operator.controller.DIAGNOSTIC_FIELDS)
        self.diagnostic_count = len(self.diagnostic_fields)
        self._no_diagnostics = (None,) * self.diagnostic_count
        self.diagnostic_mismatches = 0
        self.diagnostic_errors = 0
        step_fields, step_formats = _columns(STEP_COLUMNS)
        step_fields += [f"ctl_{name}" for name in self.diagnostic_fields]
        step_formats += [_RATE] * self.diagnostic_count
        bounds = {"capacity": capacity, "join_timeout_s": join_timeout_s}
        self.logs = {
            "steps": RecordLog(self.directory / "steps.csv", step_fields, step_formats, **bounds),
            "packets": RecordLog(self.directory / "packets.csv", *_columns(PACKET_COLUMNS), **bounds),
            "frames": RecordLog(self.directory / "frames.csv", *_columns(FRAME_COLUMNS), **bounds),
            "frame_metadata": RecordLog(self.directory / "frame_metadata.csv",
                                        *_columns(FRAME_METADATA_COLUMNS), **bounds,
                                        multi_producer=True),
        }
        self._steps = self.logs["steps"].append
        self._packets = self.logs["packets"].append
        self._frames = self.logs["frames"].append
        #: Camera senders append (camera_id, frame_seq, capture_ns, fov) from their workers.
        self.frame_metadata = self.logs["frame_metadata"]
        self.identity = dict(identity)
        self.trace = ControlTrace(self)
        operator.debug = self.trace
        self.closed = False
        self._write_run_json(None)

    # -- simulation thread -------------------------------------------------------
    def observe_frames(self, samples: Mapping[str, Any]) -> None:
        """Camera frames captured this step, with the FOV applied before the step.

        `producers.poll` runs before this step's FOV update, so the registry still
        holds the FOV the frame was rendered with (a cached value, no Webots call).
        """
        for camera_id, stream in self.cameras:
            sample = samples.get(stream)
            if sample is not None:
                meta = sample.meta
                self._frames((camera_id, meta.seq, sim_time_ns(meta.sim_time_s),
                              self.fov_registry.get(stream)))

    def packet(self, now: float, command: Any, outcome: str, reason: str | None) -> None:
        if hasattr(command, "position_error_x"):
            self._packets((command.received_s, "measurement", command.seq, command.frame_seq,
                           command.sim_time_ns, command.camera_id, command.horizontal_fov_rad,
                           command.tracking_valid, command.feedforward_valid,
                           command.gyro_enabled, command.position_error_x,
                           command.position_error_y, command.speed_feedforward_x,
                           command.speed_feedforward_y, outcome, reason))
        elif hasattr(command, "fov_rad"):
            self._packets((now, "fov", command.seq, None, None, command.camera_id,
                           command.fov_rad, None, None, None, None, None, None, None,
                           outcome, reason))
        else:
            self._packets((now, "other", getattr(command, "seq", None), None, None, None, None,
                           None, None, None, None, None, None, None, outcome, reason))

    def step(self, step_index: int, now: float, joint: Any, setpoint: Any, report: Any) -> None:
        """Called once per physics step, after the safety layer's update."""
        op, trace = self.operator, self.trace
        m = op.measurement
        measurement = _NO_MEASUREMENT if m is None else (
            m.seq, m.sim_time_ns, now - m.sim_time_ns/1e9, m.camera_id, m.horizontal_fov_rad)
        output = trace.output or (None, None)
        gyro = op.history[-1].angular_rate_rad_s if op.history else (None, None, None)
        diagnostics = trace.diagnostics
        if diagnostics is None:
            diagnostics = self._no_diagnostics
        elif len(diagnostics) != self.diagnostic_count:
            self.diagnostic_mismatches += 1
            diagnostics = self._no_diagnostics
        offset = op.offset_px
        self._steps((step_index, now, op.mode, op.authority_reason, *measurement,
                     joint.pan_rad, joint.tilt_rad, *trace.joint_rates, *output,
                     setpoint.pan_rate_rad_s, setpoint.tilt_rate_rad_s,
                     report.pan_rate_meas_rad_s, report.tilt_rate_meas_rad_s, *gyro,
                     offset[0], offset[1], trace.call_ns, trace.resets, *diagnostics))
        trace.clear()

    # -- shutdown ----------------------------------------------------------------
    def close(self) -> dict[str, Any]:
        """Drain and close every file (after the sender workers stopped)."""
        if self.closed:
            return self.stats
        self.closed = True
        self.operator.debug = None
        recorders = {name: log.close() for name, log in self.logs.items()}
        self.stats = {
            "recorders": recorders,
            "complete": all(item["complete"] for item in recorders.values())
                        and self.diagnostic_mismatches == 0,
            "diagnostic_length_mismatches": self.diagnostic_mismatches,
            "diagnostic_errors": self.diagnostic_errors,
        }
        self._write_run_json(self.stats)
        return self.stats

    def _write_run_json(self, stats: Mapping[str, Any] | None) -> None:
        document = {
            **self.identity,
            "debug_tracking": True,
            "diagnostic_fields": list(self.diagnostic_fields),
            "files": {name: {"file": log.path.name, "fields": list(log.fields)}
                      for name, log in self.logs.items()},
            "recording": stats if stats is not None else {"complete": False,
                                                          "state": "recording"},
        }
        path = self.directory / "run.json"
        temporary = path.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(document, indent=2, default=str) + "\n", encoding="utf-8")
        os.replace(temporary, path)


def _plain(value: Any) -> Any:
    from dataclasses import asdict, is_dataclass
    return asdict(value) if is_dataclass(value) and not isinstance(value, type) else value


def tower_identity(*, operator: Any, geometry: Any, timing_profile: str, step_s: float,
                   example: str, results_dir: Path, tower: str = "tower_a",
                   frame_prefix: str = "") -> dict[str, Any]:
    """The run.json identity: what the analyser needs to interpret the recording.

    `tower`, `frame_prefix` and `truth_head` say which tower this is: its frames in
    `sensor_geometry` start with `frame_prefix`, and its sensor-head truth columns
    with `truth_head` (recordings without them are the first tower's)."""
    from eo_debug import TRUTH_TIMING_RULE
    from eo_debug.ground_truth import sensor_head_label
    from eo_tracking.controller import describe_loop_model
    setup = getattr(operator.controller, "setup", None)
    loop_model, loop_model_error = describe_loop_model(operator.controller)
    return {
        "example": example,
        "tower": tower,
        "frame_prefix": frame_prefix,
        "truth_head": sensor_head_label(tower, not frame_prefix),
        "results_dir": str(results_dir),
        "timing_profile": timing_profile,
        "step_s": step_s,
        "controller": operator.controller_name,
        "controller_settings": dict(setup.settings) if setup is not None else None,
        "loop_model": loop_model,
        "loop_model_error": loop_model_error,
        "tracking_config": _plain(operator.tracking_config),
        "camera_models": {str(camera_id): _plain(model)
                          for camera_id, model in operator.camera_models.items()},
        "motors": {axis: {"min_rate_rad_s": motor.min_rate_rad_s,
                          "max_rate_rad_s": motor.max_rate_rad_s}
                   for axis, motor in zip(("pan", "tilt"), operator.motors)},
        "joint_limits": {axis: _plain(operator.control.limits_for(axis))
                         for axis in ("pan", "tilt")},
        "sensor_geometry": _plain(geometry),
        "truth_timing_rule": TRUTH_TIMING_RULE,
    }
