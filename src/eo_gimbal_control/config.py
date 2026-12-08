'EO command-policy configuration, read from the tower type in `config/towers.yaml`.'

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Final, Mapping

from eo_acquisition.layout import translate_legacy_paths
from eo_acquisition.config_loader import (
    GIMBAL_FILE,
    AcquisitionConfig,
    ConfigError,
    finite_float,
    load_documents,
    load_layout,
    select_tower,
    positive_int,
    require_key,
)

DECAY_LINEAR: Final = "linear"
DECAY_EXPONENTIAL: Final = "exponential"
DECAY_PROFILES: Final = (DECAY_LINEAR, DECAY_EXPONENTIAL)

# An exponential decay never reaches zero analytically. The commanded rate is
# forced to exactly zero after this many time constants (< 0.7 % remaining), so
# "decayed to zero" is a definite, testable state rather than an asymptote.
EXPONENTIAL_ZERO_TIME_CONSTANTS: Final = 5.0


@dataclass(frozen=True)
class AxisLimits:
    """One joint's travel interval; ±infinity denotes continuous rotation."""

    axis: str
    min_rad: float
    max_rad: float

    @property
    def travel_rad(self) -> float:
        return self.max_rad - self.min_rad


@dataclass(frozen=True)
class CommandSafetyConfig:
    """Freshness timeout and the decay applied once a command goes stale."""

    timeout_s: float
    decay_profile: str
    decay_time_s: float
    startup_zero: bool

    @property
    def decay_completes_after_s(self) -> float:
        """Time after the timeout at which the commanded rate is exactly zero."""
        if self.decay_profile == DECAY_EXPONENTIAL:
            return EXPONENTIAL_ZERO_TIME_CONSTANTS * self.decay_time_s
        return self.decay_time_s


@dataclass(frozen=True)
class LimitApproachConfig:
    approach_region_rad: float


@dataclass(frozen=True)
class CenterConfig:
    """The center pose and the shaping of the slew that reaches it."""

    pan_center_rad: float
    tilt_center_rad: float
    center_rate_rad_s: float
    approach_region_rad: float       # linear ramp-down region around the center pose
    deadband_rad: float              # |error| below this ends the slew on that axis


@dataclass(frozen=True)
class GimbalControlConfig:
    'Everything the EO command/safety layer needs, already validated.'

    pan_limits: AxisLimits
    tilt_limits: AxisLimits
    safety: CommandSafetyConfig
    limit_approach: LimitApproachConfig
    center: CenterConfig
    state_capacity: int
    command_latest_only: bool

    def limits_for(self, axis: str) -> AxisLimits:
        if axis == "pan":
            return self.pan_limits
        if axis == "tilt":
            return self.tilt_limits
        raise KeyError(f"{axis!r} is not a gimbal axis; expected 'pan' or 'tilt'.")


def _axis_limits(axis: str, section: Mapping[str, Any]) -> AxisLimits:
    path = f"gimbal.limits.{axis}"
    entry = require_key(section, axis, GIMBAL_FILE, "gimbal.limits")
    min_deg = finite_float(require_key(entry, "min_deg", GIMBAL_FILE, path),
                           f"{path}.min_deg", GIMBAL_FILE)
    max_deg = finite_float(require_key(entry, "max_deg", GIMBAL_FILE, path),
                           f"{path}.max_deg", GIMBAL_FILE)
    if min_deg >= max_deg:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path} needs min_deg < max_deg, got {min_deg} / {max_deg}."
        )
    return AxisLimits(axis, math.radians(min_deg), math.radians(max_deg))


def _safety_config(section: Mapping[str, Any]) -> CommandSafetyConfig:
    path = "gimbal.command_safety"
    timeout_s = finite_float(require_key(section, "timeout_s", GIMBAL_FILE, path),
                             f"{path}.timeout_s", GIMBAL_FILE)
    if timeout_s <= 0.0:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.timeout_s must be positive, got {timeout_s}. A zero or "
            "negative timeout would decay every command the step it arrives."
        )
    decay_time_s = finite_float(require_key(section, "decay_time_s", GIMBAL_FILE, path),
                                f"{path}.decay_time_s", GIMBAL_FILE)
    if decay_time_s <= 0.0:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.decay_time_s must be positive, got {decay_time_s}. Rates decay "
            "to zero over a configured interval; an instantaneous drop to zero is not a decay."
        )
    profile = str(require_key(section, "decay_profile", GIMBAL_FILE, path))
    if profile not in DECAY_PROFILES:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.decay_profile must be one of {list(DECAY_PROFILES)}, "
            f"got {profile!r}."
        )
    startup_zero = require_key(section, "startup_zero", GIMBAL_FILE, path)
    if startup_zero is not True:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.startup_zero must be true, got {startup_zero!r}. Zero "
            "commanded rate until the first valid movement command is a frozen requirement "
            "(docs/reference/requirements.md, Commands and safety)."
        )
    return CommandSafetyConfig(timeout_s, profile, decay_time_s, True)


def _limit_approach_config(section: Mapping[str, Any], pan: AxisLimits,
                           tilt: AxisLimits) -> LimitApproachConfig:
    path = "gimbal.limit_approach"
    region_deg = finite_float(require_key(section, "approach_region_deg", GIMBAL_FILE, path),
                              f"{path}.approach_region_deg", GIMBAL_FILE)
    if region_deg <= 0.0:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.approach_region_deg must be positive, got {region_deg}."
        )
    region_rad = math.radians(region_deg)
    for limits in (pan, tilt):
        if 2.0 * region_rad >= limits.travel_rad:
            raise ConfigError(
                f"{GIMBAL_FILE}: {path}.approach_region_deg = {region_deg} deg leaves no "
                f"unrestricted travel on the {limits.axis} axis, whose total travel is "
                f"{math.degrees(limits.travel_rad):.3f} deg."
            )
    return LimitApproachConfig(region_rad)


def _center_config(section: Mapping[str, Any], pan: AxisLimits, tilt: AxisLimits) -> CenterConfig:
    path = "gimbal.center"
    pan_deg = finite_float(require_key(section, "pan_center_deg", GIMBAL_FILE, path),
                           f"{path}.pan_center_deg", GIMBAL_FILE)
    tilt_deg = finite_float(require_key(section, "tilt_center_deg", GIMBAL_FILE, path),
                            f"{path}.tilt_center_deg", GIMBAL_FILE)
    rate = finite_float(require_key(section, "center_rate_rad_s", GIMBAL_FILE, path),
                        f"{path}.center_rate_rad_s", GIMBAL_FILE)
    if rate <= 0.0:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.center_rate_rad_s must be positive, got {rate}."
        )
    region_deg = finite_float(require_key(section, "approach_region_deg", GIMBAL_FILE, path),
                              f"{path}.approach_region_deg", GIMBAL_FILE)
    deadband_deg = finite_float(require_key(section, "deadband_deg", GIMBAL_FILE, path),
                                f"{path}.deadband_deg", GIMBAL_FILE)
    if deadband_deg <= 0.0:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.deadband_deg must be positive, got {deadband_deg}. A zero "
            "deadband can never be satisfied exactly and the center slew would never complete."
        )
    if region_deg <= deadband_deg:
        raise ConfigError(
            f"{GIMBAL_FILE}: {path}.approach_region_deg ({region_deg} deg) must be larger than "
            f"{path}.deadband_deg ({deadband_deg} deg); the ramp-down region has to contain the "
            "deadband it decelerates into."
        )
    for value_deg, limits in ((pan_deg, pan), (tilt_deg, tilt)):
        value_rad = math.radians(value_deg)
        if not limits.min_rad <= value_rad <= limits.max_rad:
            raise ConfigError(
                f"{GIMBAL_FILE}: {path}.{limits.axis}_center_deg = {value_deg} deg is outside the "
                f"configured {limits.axis} limits "
                f"[{math.degrees(limits.min_rad):.3f}, {math.degrees(limits.max_rad):.3f}] deg."
            )
    return CenterConfig(
        pan_center_rad=math.radians(pan_deg),
        tilt_center_rad=math.radians(tilt_deg),
        center_rate_rad_s=rate,
        approach_region_rad=math.radians(region_deg),
        deadband_rad=math.radians(deadband_deg),
    )


def build_control_config(gimbal: Mapping[str, Any]) -> GimbalControlConfig:
    """Validate a pre-layout gimbal document (one tower's type values) into policy configuration."""
    limits_section = require_key(gimbal, "gimbal.limits", GIMBAL_FILE)
    pan = _axis_limits("pan", limits_section)
    tilt = _axis_limits("tilt", limits_section)
    queues = require_key(gimbal, "gimbal.queues", GIMBAL_FILE)
    latest_only = require_key(queues, "command_latest_only", GIMBAL_FILE, "gimbal.queues")
    if latest_only is not True:
        raise ConfigError(
            f"{GIMBAL_FILE}: gimbal.queues.command_latest_only must be true, got {latest_only!r}. "
            "Incoming commands are latest-valid-command-wins with no backlog replay "
            "(docs/reference/requirements.md §5.2)."
        )
    return GimbalControlConfig(
        pan_limits=pan,
        tilt_limits=tilt,
        safety=_safety_config(require_key(gimbal, "gimbal.command_safety", GIMBAL_FILE)),
        limit_approach=_limit_approach_config(
            require_key(gimbal, "gimbal.limit_approach", GIMBAL_FILE), pan, tilt),
        center=_center_config(require_key(gimbal, "gimbal.center", GIMBAL_FILE), pan, tilt),
        state_capacity=positive_int(
            require_key(queues, "gimbal_state_capacity", GIMBAL_FILE, "gimbal.queues"),
            "gimbal.queues.gimbal_state_capacity", GIMBAL_FILE),
        command_latest_only=True,
    )


def check_consistency(control: GimbalControlConfig, acquisition: AcquisitionConfig) -> None:
    """Cross-check the policy configuration against the device envelopes.

    The center policy commands a rate through the same low-level adapter as any
    other motion, and that adapter *rejects* rather than clamps. A center rate
    outside the commandable range would therefore fail mid-slew instead of at
    startup, which is precisely what startup validation exists to prevent.
    """
    rate = control.center.center_rate_rad_s
    for motor in (acquisition.pan_motor, acquisition.tilt_motor):
        if not motor.min_rate_rad_s <= rate <= motor.max_rate_rad_s:
            raise ConfigError(
                f"{GIMBAL_FILE}: gimbal.center.center_rate_rad_s = {rate} rad/s is outside the "
                f"configured rate_command_range for {motor.name} "
                f"[{motor.min_rate_rad_s:.6f}, {motor.max_rate_rad_s:.6f}] rad/s; the center "
                "policy commands rates through the same validated adapter as any other motion."
            )


def load_control_config(project_root: Path,
                        acquisition: AcquisitionConfig | None = None,
                        tower: str | None = None) -> GimbalControlConfig:
    'Read and validate one tower\'s EO policy configuration (the only tower by default).'
    spec = select_tower(load_layout(project_root), tower)
    _sensors, gimbal, _simulation = load_documents(project_root, spec.name)
    try:
        control = build_control_config(gimbal)
        if acquisition is not None:
            check_consistency(control, acquisition)
    except ConfigError as error:
        raise ConfigError(translate_legacy_paths(str(error), spec)) from error
    return control
