'Direct low-level device adapters for the gimbal motors and camera FOV.'

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Final

from . import device_table as dt
from .config_loader import AcquisitionConfig, CameraConfig, MotorConfig
from .diagnostics import (
    EVENT_FOV_APPLIED,
    EVENT_FOV_REJECTED,
    EVENT_RATE_REJECTED,
    DiagnosticLog,
)
from .samples import FovSelection, RateSetpoint

# Tolerance when comparing an applied FOV with the requested one (radians).
FOV_MATCH_TOLERANCE_RAD: Final = 1e-6


@dataclass(frozen=True)
class FovSlewUpdate:
    camera_name: str
    applied_fov_rad: float
    target_fov_rad: float
    complete: bool


class AdapterError(RuntimeError):
    """Raised when a setpoint cannot be applied to the underlying device."""


class MotorRateAdapter:
    'Applies raw pan/tilt rate setpoints to the two RotationalMotors.'

    def __init__(self, pan_motor: Any, tilt_motor: Any, config: AcquisitionConfig,
                 diagnostics: DiagnosticLog) -> None:
        self.pan_motor = pan_motor
        self.tilt_motor = tilt_motor
        self.pan_config: MotorConfig = config.pan_motor
        self.tilt_config: MotorConfig = config.tilt_motor
        self.diagnostics = diagnostics
        self.applied_setpoints = 0
        self.rejected_setpoints = 0
        self._last_applied: RateSetpoint | None = None
        for motor in (self.pan_motor, self.tilt_motor):
            motor.setPosition(math.inf)
            motor.setVelocity(0.0)

    @property
    def last_applied(self) -> RateSetpoint | None:
        return self._last_applied

    def _validate(self, axis: str, rate_rad_s: float, motor_config: MotorConfig) -> None:
        if not math.isfinite(rate_rad_s):
            raise AdapterError(f"{axis} rate setpoint must be finite, got {rate_rad_s!r}.")
        if not motor_config.min_rate_rad_s <= rate_rad_s <= motor_config.max_rate_rad_s:
            raise AdapterError(
                f"{axis} rate setpoint {rate_rad_s:.6f} rad/s is outside the configured "
                f"config/gimbal.yaml rate_command_range "
                f"[{motor_config.min_rate_rad_s:.6f}, {motor_config.max_rate_rad_s:.6f}] rad/s. "
                "This low-level adapter rejects rather than clamps; the safety layer owns clamping."
            )

    def apply(self, setpoint: RateSetpoint) -> None:
        """Apply one validated rate setpoint to both axes."""
        try:
            self._validate("pan", setpoint.pan_rate_rad_s, self.pan_config)
            self._validate("tilt", setpoint.tilt_rate_rad_s, self.tilt_config)
        except AdapterError as error:
            self.rejected_setpoints += 1
            self.diagnostics.record(
                setpoint.sim_time_s, dt.PAN_MOTOR, EVENT_RATE_REJECTED, str(error),
            )
            raise
        self.pan_motor.setVelocity(setpoint.pan_rate_rad_s)
        self.tilt_motor.setVelocity(setpoint.tilt_rate_rad_s)
        self.applied_setpoints += 1
        self._last_applied = setpoint


class CameraFovAdapter:
    """Applies raw FOV selections to the commandable cameras (1 and 2).

    Camera 3 is fixed for the whole run (docs/requirements.md §2) and every
    selection naming it is rejected here, at the device boundary.
    """

    def __init__(self, cameras: dict[str, Any], config: AcquisitionConfig,
                 diagnostics: DiagnosticLog) -> None:
        missing = [name for name in dt.CAMERA_NAMES if name not in cameras]
        if missing:
            raise AdapterError(f"CameraFovAdapter is missing camera device(s): {missing}.")
        self.cameras = cameras
        self.config = config
        self.diagnostics = diagnostics
        self.applied_selections = 0
        self.rejected_selections = 0

    def commandable_cameras(self) -> tuple[str, ...]:
        return tuple(name for name, camera in self.config.cameras.items() if camera.fov_commandable)

    def presets_rad(self, camera_name: str) -> tuple[float, ...]:
        return self._camera_config(camera_name).fov_presets_rad

    def active_fov_rad(self, camera_name: str) -> float:
        self._camera_config(camera_name)
        return float(self.cameras[camera_name].getFov())

    def _camera_config(self, camera_name: str) -> CameraConfig:
        try:
            return self.config.cameras[camera_name]
        except KeyError:
            raise AdapterError(
                f"{camera_name!r} is not a frozen camera; expected one of {list(dt.CAMERA_NAMES)}."
            ) from None

    def apply(self, selection: FovSelection) -> None:
        """Apply one FOV selection, rejecting anything the configuration forbids."""
        try:
            camera_config = self._camera_config(selection.camera_name)
            if not camera_config.fov_commandable:
                raise AdapterError(
                    f"{selection.camera_name!r} is not FOV-commandable: its FOV is fixed for the "
                    "whole run (config/sensors.yaml fov_commandable: false)."
                )
            if not camera_config.min_fov_rad <= selection.fov_rad <= camera_config.max_fov_rad:
                raise AdapterError(
                    f"{selection.camera_name!r} FOV {math.degrees(selection.fov_rad):.3f} deg is "
                    f"outside its configured envelope "
                    f"[{math.degrees(camera_config.min_fov_rad):.3f}, "
                    f"{math.degrees(camera_config.max_fov_rad):.3f}] deg."
                )
            if not any(math.isclose(selection.fov_rad, preset, abs_tol=FOV_MATCH_TOLERANCE_RAD)
                       for preset in camera_config.fov_presets_rad):
                raise AdapterError(
                    f"{selection.camera_name!r} FOV {math.degrees(selection.fov_rad):.3f} deg is "
                    f"not one of its configured presets "
                    f"{[round(math.degrees(preset), 3) for preset in camera_config.fov_presets_rad]} deg."
                )
        except AdapterError as error:
            self.rejected_selections += 1
            self.diagnostics.record(
                selection.sim_time_s, selection.camera_name, EVENT_FOV_REJECTED, str(error),
            )
            raise

        camera = self.cameras[selection.camera_name]
        camera.setFov(selection.fov_rad)
        applied = float(camera.getFov())
        if not math.isclose(applied, selection.fov_rad, abs_tol=FOV_MATCH_TOLERANCE_RAD):
            self.rejected_selections += 1
            message = (
                f"{selection.camera_name!r} did not accept "
                f"{math.degrees(selection.fov_rad):.3f} deg; the node reports "
                f"{math.degrees(applied):.3f} deg."
            )
            self.diagnostics.record(
                selection.sim_time_s, selection.camera_name, EVENT_FOV_REJECTED, message,
            )
            raise AdapterError(message)
        self.applied_selections += 1
        self.diagnostics.record(
            selection.sim_time_s, selection.camera_name, EVENT_FOV_APPLIED,
            f"{math.degrees(applied):.3f} deg",
        )

    def apply_runtime_value(self, camera_name: str, fov_rad: float) -> float:
        """Apply an internal actuator position between commanded presets.

        External commands are still preset-only and go through `apply`. This
        narrower primitive exists for a finite-rate zoom actuator to traverse
        the configured envelope without redefining the FovCommand contract.
        Camera 3 remains ineligible. The actual device value is returned so
        metadata can report it rather than the target endpoint.
        """
        camera_config = self._camera_config(camera_name)
        if not camera_config.fov_commandable:
            raise AdapterError(
                f"{camera_name!r} is not FOV-commandable and cannot be slewed.")
        if not math.isfinite(fov_rad) or not camera_config.min_fov_rad <= fov_rad <= camera_config.max_fov_rad:
            raise AdapterError(
                f"{camera_name!r} runtime FOV {math.degrees(fov_rad):.3f} deg is outside "
                f"[{math.degrees(camera_config.min_fov_rad):.3f}, "
                f"{math.degrees(camera_config.max_fov_rad):.3f}] deg.")
        camera = self.cameras[camera_name]
        camera.setFov(fov_rad)
        applied = float(camera.getFov())
        if not math.isclose(applied, fov_rad, abs_tol=FOV_MATCH_TOLERANCE_RAD):
            raise AdapterError(
                f"{camera_name!r} did not accept runtime FOV "
                f"{math.degrees(fov_rad):.3f} deg; device reports "
                f"{math.degrees(applied):.3f} deg.")
        return applied


class FiniteRateFovActuator:
    'Move commandable cameras continuously between preset endpoints.'

    def __init__(self, adapter: CameraFovAdapter, slew_rate_rad_s: float,
                 step_period_s: float) -> None:
        if (not math.isfinite(slew_rate_rad_s) or slew_rate_rad_s <= 0.0
                or not math.isfinite(step_period_s) or step_period_s <= 0.0):
            raise ValueError("FOV slew rate and step period must be finite and positive")
        self.adapter = adapter
        self.max_delta_rad = slew_rate_rad_s * step_period_s
        self.targets: dict[str, float] = {}

    def retarget(self, selection: FovSelection) -> None:
        camera = self.adapter._camera_config(selection.camera_name)
        if not camera.fov_commandable:
            raise AdapterError(
                f"{selection.camera_name!r} is not FOV-commandable and cannot be slewed.")
        if not any(math.isclose(selection.fov_rad, preset,
                                abs_tol=FOV_MATCH_TOLERANCE_RAD)
                   for preset in camera.fov_presets_rad):
            raise AdapterError(
                f"{selection.camera_name!r} target must be a configured FOV preset.")
        self.targets[selection.camera_name] = selection.fov_rad

    def step(self) -> tuple[FovSlewUpdate, ...]:
        updates: list[FovSlewUpdate] = []
        completed: list[str] = []
        for camera_name, target in self.targets.items():
            current = self.adapter.active_fov_rad(camera_name)
            delta = target - current
            requested = target if abs(delta) <= self.max_delta_rad else (
                current + math.copysign(self.max_delta_rad, delta))
            applied = self.adapter.apply_runtime_value(camera_name, requested)
            complete = math.isclose(applied, target, abs_tol=FOV_MATCH_TOLERANCE_RAD)
            updates.append(FovSlewUpdate(camera_name, applied, target, complete))
            if complete:
                completed.append(camera_name)
        for camera_name in completed:
            del self.targets[camera_name]
        return tuple(updates)
