'The EO gimbal command, safety, and limit-control layer.'

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Any, ClassVar

from eo_acquisition import device_table as dt
from eo_acquisition.config_loader import AcquisitionConfig, MotorConfig
from eo_acquisition.diagnostics import DiagnosticLog
from eo_acquisition.samples import FovSelection, RateSetpoint

from . import events as ev
from .commands import (
    Command,
    CommandRejected,
    CenterCommand,
    FovCommand,
    MovementCommand,
    RejectReason,
    StopCommand,
    kind_of,
    resolve_fov,
    validate_envelope,
    validate_movement,
)
from .config import (
    DECAY_EXPONENTIAL,
    DECAY_LINEAR,
    EXPONENTIAL_ZERO_TIME_CONSTANTS,
    AxisLimits,
    CommandSafetyConfig,
    GimbalControlConfig,
    check_consistency,
)


class SafetyState(str, Enum):
    """Reported safety state (`docs/reference/requirements.md` §5.7).

    `timed_out` is an addition to the enum sketched in §5.7, which lists its
    values as examples. Separating "still decaying" from "decay finished, rate
    is zero" makes the fail-safe visible as a transition in the evidence instead
    of a single state that means two different things.
    """

    STARTUP_ZERO = "startup_zero"
    ACTIVE = "active"
    TIMEOUT_DECAY = "timeout_decay"
    TIMED_OUT = "timed_out"
    STOPPED = "stopped"
    CENTERING = "centering"


class LimitState(str, Enum):
    """Per-axis limit state (`docs/reference/requirements.md` §5.7)."""

    OK = "ok"
    APPROACH_MIN = "approach_min"
    AT_MIN = "at_min"
    APPROACH_MAX = "approach_max"
    AT_MAX = "at_max"


@dataclass(frozen=True)
class GimbalStateReport:
    """One reported gimbal state (`docs/reference/requirements.md` §5.7)."""

    sim_timestamp: float
    pan_position_rad: float
    tilt_position_rad: float
    pan_rate_cmd_rad_s: float
    tilt_rate_cmd_rad_s: float
    pan_rate_meas_rad_s: float | None
    tilt_rate_meas_rad_s: float | None
    pan_limit_state: LimitState
    tilt_limit_state: LimitState
    command_age_s: float | None
    safety_state: SafetyState
    active_fov_cam1_rad: float
    active_fov_cam2_rad: float
    active_fov_cam3_rad: float
    last_accepted_seq: int | None
    accepted_commands: int
    rejected_commands: int

    # ClassVar, not a field: a `Final` annotation would become a dataclass field.
    FIELDNAMES: ClassVar[tuple[str, ...]] = (
        "sim_timestamp", "pan_position_rad", "tilt_position_rad",
        "pan_rate_cmd_rad_s", "tilt_rate_cmd_rad_s",
        "pan_rate_meas_rad_s", "tilt_rate_meas_rad_s",
        "pan_limit_state", "tilt_limit_state", "command_age_s", "safety_state",
        "active_fov_cam1_rad", "active_fov_cam2_rad", "active_fov_cam3_rad", "last_accepted_seq",
        "accepted_commands", "rejected_commands",
    )

    def as_row(self) -> dict[str, Any]:
        """Flat, CSV-ready row. `None` becomes an empty field, never a 0."""
        row: dict[str, Any] = {}
        for field in self.FIELDNAMES:
            value = getattr(self, field)
            if value is None:
                row[field] = ""
            elif isinstance(value, Enum):
                row[field] = value.value
            elif isinstance(value, float):
                row[field] = f"{value:.6f}"
            else:
                row[field] = value
        return row


def decay_factor(since_timeout_s: float, safety: CommandSafetyConfig) -> float:
    """Fraction of the last commanded rate still applied, in [0, 1].

    `since_timeout_s` is measured from the moment the command went stale, not
    from when it arrived, so the rate is held at full value for the whole
    freshness timeout and only then decays.
    """
    if since_timeout_s <= 0.0:
        return 1.0
    if safety.decay_profile == DECAY_LINEAR:
        factor = 1.0 - since_timeout_s / safety.decay_time_s
        # Same boundary reasoning as the exponential cutoff below: a residual of
        # a few ULPs is zero, and reporting it as "still decaying" for one more
        # step would misdescribe the fail-safe in the evidence.
        return factor if factor > 1e-9 else 0.0
    if safety.decay_profile == DECAY_EXPONENTIAL:
        # The cutoff is compared with a tolerance because `since` is a difference
        # of simulation times: an 8 ms step landing exactly on the cutoff must not
        # miss it by one ULP and hold a nonzero rate for another whole step.
        if since_timeout_s >= (1.0 - 1e-9) * EXPONENTIAL_ZERO_TIME_CONSTANTS * safety.decay_time_s:
            return 0.0
        return math.exp(-since_timeout_s / safety.decay_time_s)
    raise ValueError(f"Unsupported decay profile {safety.decay_profile!r}.")


def limit_state_for(position_rad: float, limits: AxisLimits, approach_region_rad: float) -> LimitState:
    """Classify one axis position against its limits and approach region."""
    if position_rad <= limits.min_rad:
        return LimitState.AT_MIN
    if position_rad >= limits.max_rad:
        return LimitState.AT_MAX
    if position_rad - limits.min_rad < approach_region_rad:
        return LimitState.APPROACH_MIN
    if limits.max_rad - position_rad < approach_region_rad:
        return LimitState.APPROACH_MAX
    return LimitState.OK


def limit_shaped_rate(rate_rad_s: float, position_rad: float, limits: AxisLimits,
                      approach_region_rad: float) -> float:
    """Scale an *outward* rate down inside the approach region, zero at the limit.

    The scale is linear in remaining distance, so a joint driven at a constant
    outward rate decelerates smoothly across the region instead of hitting the
    mechanical stop at full speed. Inward motion is never restricted.
    """
    if rate_rad_s > 0.0:
        remaining = limits.max_rad - position_rad
    elif rate_rad_s < 0.0:
        remaining = position_rad - limits.min_rad
    else:
        return 0.0
    if remaining <= 0.0:
        return 0.0
    if remaining >= approach_region_rad:
        return rate_rad_s
    return rate_rad_s * (remaining / approach_region_rad)


class GimbalCommandController:
    'Command validation, fail-safe policy, and limit protection for the gimbal.'

    def __init__(self, control: GimbalControlConfig, acquisition: AcquisitionConfig,
                 diagnostics: DiagnosticLog) -> None:
        check_consistency(control, acquisition)
        self.control = control
        self.acquisition = acquisition
        self.diagnostics = diagnostics
        self.pan_motor: MotorConfig = acquisition.pan_motor
        self.tilt_motor: MotorConfig = acquisition.tilt_motor

        self._now_s: float = 0.0
        self._last_accepted_seq: int | None = None
        self._movement: MovementCommand | None = None
        self._stop_latched: bool = False
        self._centering: bool = False
        self._decay_started_logged: bool = False
        self._decay_complete_logged: bool = False

        self._commanded = (0.0, 0.0)
        self._safety_state = SafetyState.STARTUP_ZERO
        self._limit_states = {"pan": LimitState.OK, "tilt": LimitState.OK}
        self._limit_clamped = {"pan": False, "tilt": False}
        self._position = (control.center.pan_center_rad, control.center.tilt_center_rad)
        self._measured_rate: tuple[float | None, float | None] = (None, None)
        self._last_position_sample: tuple[float, float, float] | None = None

        self._pending_fov: list[FovSelection] = []
        self._active_fov = {
            name: camera.initial_fov_rad for name, camera in acquisition.cameras.items()
        }

        self.accepted_commands = 0
        self.rejected_commands = 0
        self.accepted_by_kind: dict[str, int] = {}
        self.rejected_by_reason: dict[str, int] = {}

        self.diagnostics.record(
            0.0, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_STARTUP_ZERO,
            "commanded rate is zero until the first valid movement command "
            f"(timeout {control.safety.timeout_s:.3f} s, {control.safety.decay_profile} decay over "
            f"{control.safety.decay_time_s:.3f} s).",
        )

    # ---- command intake -------------------------------------------------

    def submit(self, command: Command, now_s: float) -> CommandRejected | None:
        """Validate and latch one command. Returns None when accepted.

        A refusal is counted and logged; it never raises, because a bad command
        from an external sender is an expected event, not a controller fault.
        """
        self._advance_time(now_s)
        rejection = validate_envelope(command, self._now_s, self._last_accepted_seq)
        if rejection is None:
            rejection = self._validate_payload(command)
        if rejection is not None:
            return self._reject(command, rejection)

        # Accepted: the shared sequence space advances for every command kind, so
        # a late duplicate of any kind can never be replayed behind a newer one.
        self._last_accepted_seq = command.seq
        self.accepted_commands += 1
        kind = kind_of(command)
        self.accepted_by_kind[kind] = self.accepted_by_kind.get(kind, 0) + 1
        self._apply_accepted(command)
        self.diagnostics.record(
            self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_COMMAND_ACCEPTED,
            self._describe(command), seq=command.seq,
        )
        return None

    def _validate_payload(self, command: Command) -> CommandRejected | None:
        if isinstance(command, MovementCommand):
            return validate_movement(command, self.pan_motor, self.tilt_motor)
        if isinstance(command, FovCommand):
            resolved = resolve_fov(command, self.acquisition.cameras)
            return resolved if isinstance(resolved, CommandRejected) else None
        if isinstance(command, (CenterCommand, StopCommand)):
            return None
        return CommandRejected(
            RejectReason.NOT_A_COMMAND, f"{type(command).__name__} is not a gimbal command.",
        )

    def _apply_accepted(self, command: Command) -> None:
        if isinstance(command, MovementCommand):
            first = self._movement is None
            self._movement = command
            self._decay_started_logged = False
            self._decay_complete_logged = False
            if self._stop_latched:
                self._stop_latched = False
                self.diagnostics.record(
                    self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_STOP_RELEASED,
                    "a valid movement command released the zero-rate latch.", seq=command.seq,
                )
            if self._centering:
                self._centering = False
                self.diagnostics.record(
                    self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_CENTER_COMPLETE,
                    "center slew abandoned: a valid movement command took over.", seq=command.seq,
                )
            if first:
                self.diagnostics.record(
                    self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_FIRST_MOVEMENT_COMMAND,
                    f"pan {command.pan_rate_rad_s:.6f} rad/s, tilt {command.tilt_rate_rad_s:.6f} rad/s",
                    seq=command.seq,
                )
        elif isinstance(command, FovCommand):
            selection = resolve_fov(command, self.acquisition.cameras)
            assert isinstance(selection, FovSelection)  # validated above
            self._pending_fov.append(selection)
        elif isinstance(command, StopCommand):
            self._stop_latched = True
            self._centering = False
            self.diagnostics.record(
                self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_STOP_LATCHED,
                "commanded rates are zero until a new valid movement command arrives; this is "
                "not a position hold.", seq=command.seq,
            )
        elif isinstance(command, CenterCommand):
            self._centering = True
            self._stop_latched = False
            self.diagnostics.record(
                self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_CENTER_STARTED,
                f"slewing to pan {math.degrees(self.control.center.pan_center_rad):.3f} deg, "
                f"tilt {math.degrees(self.control.center.tilt_center_rad):.3f} deg at "
                f"{self.control.center.center_rate_rad_s:.6f} rad/s.", seq=command.seq,
            )

    def _reject(self, command: Command, rejection: CommandRejected) -> CommandRejected:
        self.rejected_commands += 1
        key = rejection.reason.value
        self.rejected_by_reason[key] = self.rejected_by_reason.get(key, 0) + 1
        seq = command.seq if isinstance(command.seq, int) and not isinstance(command.seq, bool) else None
        self.diagnostics.record(
            self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_COMMAND_REJECTED,
            str(rejection), seq=seq,
        )
        return rejection

    @staticmethod
    def _describe(command: Command) -> str:
        if isinstance(command, MovementCommand):
            return (f"movement: pan {command.pan_rate_rad_s:.6f} rad/s, "
                    f"tilt {command.tilt_rate_rad_s:.6f} rad/s")
        if isinstance(command, FovCommand):
            return f"fov: camera_id {command.camera_id} -> {math.degrees(command.fov_rad):.3f} deg"
        return kind_of(command)

    # ---- per-step resolution --------------------------------------------

    def update(self, now_s: float, pan_rad: float, tilt_rad: float) -> RateSetpoint:
        """Resolve the commanded rate for this step and return it as a setpoint."""
        self._advance_time(now_s)
        for label, value in (("pan", pan_rad), ("tilt", tilt_rad)):
            if not math.isfinite(value):
                raise ValueError(
                    f"measured {label} position must be finite, got {value!r}; the joint-state "
                    "stream is broken and no safe rate can be resolved from it."
                )
        self._update_measured_rates(pan_rad, tilt_rad)
        self._position = (pan_rad, tilt_rad)

        demand, state = self._resolve_demand(pan_rad, tilt_rad)
        pan_rate = self._shape("pan", demand[0], pan_rad)
        tilt_rate = self._shape("tilt", demand[1], tilt_rad)
        self._update_limit_states(pan_rad, tilt_rad)

        self._commanded = (pan_rate, tilt_rate)
        self._safety_state = state
        return RateSetpoint(sim_time_s=self._now_s, pan_rate_rad_s=pan_rate,
                            tilt_rate_rad_s=tilt_rate)

    def _resolve_demand(self, pan_rad: float, tilt_rad: float) -> tuple[tuple[float, float], SafetyState]:
        if self._stop_latched:
            return (0.0, 0.0), SafetyState.STOPPED
        if self._centering:
            return self._center_demand(pan_rad, tilt_rad)
        if self._movement is None:
            return (0.0, 0.0), SafetyState.STARTUP_ZERO

        age = self._now_s - self._movement.sim_timestamp
        safety = self.control.safety
        if age <= safety.timeout_s:
            return (self._movement.pan_rate_rad_s, self._movement.tilt_rate_rad_s), SafetyState.ACTIVE

        factor = decay_factor(age - safety.timeout_s, safety)
        if not self._decay_started_logged:
            self._decay_started_logged = True
            self.diagnostics.record(
                self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_TIMEOUT_DECAY_STARTED,
                f"no movement command for {age:.3f} s (timeout {safety.timeout_s:.3f} s); "
                f"{safety.decay_profile} decay to zero over {safety.decay_completes_after_s:.3f} s.",
                seq=self._movement.seq,
            )
        if factor <= 0.0:
            if not self._decay_complete_logged:
                self._decay_complete_logged = True
                self.diagnostics.record(
                    self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_TIMEOUT_DECAY_COMPLETE,
                    "commanded rate reached zero; the last nonzero rate is not retained.",
                    seq=self._movement.seq,
                )
            return (0.0, 0.0), SafetyState.TIMED_OUT
        return ((self._movement.pan_rate_rad_s * factor,
                 self._movement.tilt_rate_rad_s * factor), SafetyState.TIMEOUT_DECAY)

    def _center_demand(self, pan_rad: float,
                       tilt_rad: float) -> tuple[tuple[float, float], SafetyState]:
        """Controlled local slew toward the configured center pose.

        Full rate outside the approach region, ramping linearly to zero inside
        it, so the head decelerates into center rather than stopping dead on
        arrival. Center is a slew and not a hold: once both axes are inside the
        deadband it latches zero rate and stops correcting.
        """
        center = self.control.center
        rates = []
        settled = True
        for axis, position, target in (("pan", pan_rad, center.pan_center_rad),
                                       ("tilt", tilt_rad, center.tilt_center_rad)):
            error = target - position
            if axis == "pan" and math.isinf(self.control.pan_limits.travel_rad):
                error = math.remainder(error, 2 * math.pi)
            if abs(error) <= center.deadband_rad:
                rates.append(0.0)
                continue
            settled = False
            scale = min(1.0, abs(error) / center.approach_region_rad)
            rates.append(math.copysign(center.center_rate_rad_s * scale, error))
        if settled:
            self._centering = False
            self._stop_latched = True
            self.diagnostics.record(
                self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_CENTER_COMPLETE,
                f"center reached: pan {math.degrees(pan_rad):.3f} deg, "
                f"tilt {math.degrees(tilt_rad):.3f} deg, both within "
                f"{math.degrees(center.deadband_rad):.3f} deg. Zero rate is now latched; center "
                "is a slew, not a position hold.",
            )
            return (0.0, 0.0), SafetyState.STOPPED
        return (rates[0], rates[1]), SafetyState.CENTERING

    def _shape(self, axis: str, rate_rad_s: float, position_rad: float) -> float:
        limits = self.control.limits_for(axis)
        shaped = limit_shaped_rate(rate_rad_s, position_rad, limits,
                                   self.control.limit_approach.approach_region_rad)
        clamped = rate_rad_s != 0.0 and shaped == 0.0
        # Logged on the rising edge only: a joint held against its limit would
        # otherwise emit one record every 8 ms and evict the rest of the log.
        if clamped and not self._limit_clamped[axis]:
            self.diagnostics.record(
                self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_LIMIT_CLAMPED,
                f"{axis} outward rate {rate_rad_s:.6f} rad/s clamped to zero at "
                f"{math.degrees(position_rad):.3f} deg against the configured "
                f"[{math.degrees(limits.min_rad):.3f}, {math.degrees(limits.max_rad):.3f}] deg limits.",
            )
        self._limit_clamped[axis] = clamped
        return shaped

    def _update_limit_states(self, pan_rad: float, tilt_rad: float) -> None:
        region = self.control.limit_approach.approach_region_rad
        for axis, position in (("pan", pan_rad), ("tilt", tilt_rad)):
            state = limit_state_for(position, self.control.limits_for(axis), region)
            if state is not self._limit_states[axis]:
                self.diagnostics.record(
                    self._now_s, ev.STREAM_GIMBAL_COMMAND, ev.EVENT_LIMIT_STATE_CHANGED,
                    f"{axis}: {self._limit_states[axis].value} -> {state.value} at "
                    f"{math.degrees(position):.3f} deg",
                )
                self._limit_states[axis] = state

    def _update_measured_rates(self, pan_rad: float, tilt_rad: float) -> None:
        """Differentiate the joint-state stream for the reported measured rates."""
        previous = self._last_position_sample
        if previous is not None:
            dt_s = self._now_s - previous[0]
            if dt_s > 0.0:
                self._measured_rate = ((pan_rad - previous[1]) / dt_s,
                                       (tilt_rad - previous[2]) / dt_s)
        self._last_position_sample = (self._now_s, pan_rad, tilt_rad)

    def _advance_time(self, now_s: float) -> None:
        if not math.isfinite(now_s) or now_s < 0.0:
            raise ValueError(f"simulation time must be finite and non-negative, got {now_s!r}.")
        if now_s < self._now_s:
            raise ValueError(
                f"simulation time went backwards ({self._now_s:.6f} s -> {now_s:.6f} s). Command "
                "freshness is measured in simulation time and cannot be resolved from a "
                "non-monotonic clock."
            )
        self._now_s = now_s

    # ---- outputs ---------------------------------------------------------

    def take_pending_fov_selections(self) -> tuple[FovSelection, ...]:
        """Drain accepted FOV selections for the caller to apply to the adapter."""
        pending = tuple(self._pending_fov)
        self._pending_fov.clear()
        return pending

    def note_fov_applied(self, camera_name: str, fov_rad: float) -> None:
        """Record the FOV the device actually reports after an applied selection.

        The report shows what the camera *is* set to, not what was requested, so
        a selection the device silently declined cannot be reported as active.
        """
        if camera_name not in self._active_fov:
            raise KeyError(
                f"{camera_name!r} is not a camera on this tower; it carries {list(self._active_fov)}."
            )
        self._active_fov[camera_name] = fov_rad

    @property
    def command_age_s(self) -> float | None:
        """Simulation time since the last accepted movement command, or None."""
        if self._movement is None:
            return None
        return self._now_s - self._movement.sim_timestamp

    @property
    def safety_state(self) -> SafetyState:
        return self._safety_state

    @property
    def commanded_rates(self) -> tuple[float, float]:
        return self._commanded

    def report(self) -> GimbalStateReport:
        """The current gimbal state (`docs/reference/requirements.md` §5.7)."""
        return GimbalStateReport(
            sim_timestamp=self._now_s,
            pan_position_rad=self._position[0],
            tilt_position_rad=self._position[1],
            pan_rate_cmd_rad_s=self._commanded[0],
            tilt_rate_cmd_rad_s=self._commanded[1],
            pan_rate_meas_rad_s=self._measured_rate[0],
            tilt_rate_meas_rad_s=self._measured_rate[1],
            pan_limit_state=self._limit_states["pan"],
            tilt_limit_state=self._limit_states["tilt"],
            command_age_s=self.command_age_s,
            safety_state=self._safety_state,
            # NaN when the camera is not on this tower (the wire keeps all three slots).
            active_fov_cam1_rad=self._active_fov.get(dt.STREAM_CAM1, math.nan),
            active_fov_cam2_rad=self._active_fov.get(dt.STREAM_CAM2, math.nan),
            active_fov_cam3_rad=self._active_fov.get(dt.STREAM_CAM3, math.nan),
            last_accepted_seq=self._last_accepted_seq,
            accepted_commands=self.accepted_commands,
            rejected_commands=self.rejected_commands,
        )

    def summary_lines(self) -> list[str]:
        """Human-readable end-of-run summary for the console and the report."""
        lines = [
            f"commands accepted: {self.accepted_commands} "
            f"({', '.join(f'{k}={v}' for k, v in sorted(self.accepted_by_kind.items())) or 'none'})",
            f"commands rejected: {self.rejected_commands}",
        ]
        lines += [f"  {reason}: {count}" for reason, count in sorted(self.rejected_by_reason.items())]
        return lines
