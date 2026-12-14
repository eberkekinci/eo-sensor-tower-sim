'Logical command messages for the one gimbal movement-command stream.'

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Final, Union

from eo_acquisition import device_table as dt
from eo_acquisition.config_loader import CameraConfig, MotorConfig
from eo_acquisition.samples import FovSelection

# A command timestamped later than the controller's current simulation time is a
# sender bug, not a fresh command. The tolerance only absorbs float round-trip
# noise on an otherwise identical sim-time value.
FUTURE_TIMESTAMP_TOLERANCE_S: Final = 1e-9

# Tolerance when matching a requested FOV against a configured preset (radians).
# Mirrors `eo_acquisition.adapters.FOV_MATCH_TOLERANCE_RAD` so a selection this
# layer accepts is never rejected by the device adapter underneath it.
FOV_MATCH_TOLERANCE_RAD: Final = 1e-6


@dataclass(frozen=True)
class MovementCommand:
    """PRIMARY command: one pan-rate/tilt-rate pair (`requirements.md` §5.2)."""

    sim_timestamp: float
    seq: int
    pan_rate_rad_s: float
    tilt_rate_rad_s: float


@dataclass(frozen=True)
class FovCommand:
    """Horizontal-FOV selection for one zoomable camera (`requirements.md` §5.3)."""

    sim_timestamp: float
    seq: int
    camera_id: int                   # 1-3; only a fov_commandable camera accepts it
    fov_rad: float


@dataclass(frozen=True)
class CenterCommand:
    """Return to the configured center orientation (`requirements.md` §5.4).

    A controlled *local* policy, explicitly not a camera-handover operation.
    """

    sim_timestamp: float
    seq: int


@dataclass(frozen=True)
class StopCommand:
    """Commanded rates become zero (`requirements.md` §5.5).

    Not a position hold: no hold controller exists, so the head is free to be
    moved by gravity, vehicle motion, or residual joint dynamics after a stop.
    """

    sim_timestamp: float
    seq: int


Command = Union[MovementCommand, FovCommand, CenterCommand, StopCommand]

COMMAND_KINDS: Final = {
    MovementCommand: "movement",
    FovCommand: "fov",
    CenterCommand: "center",
    StopCommand: "stop",
}


def kind_of(command: Command) -> str:
    """Short name of a command's kind, for logs and counters."""
    try:
        return COMMAND_KINDS[type(command)]
    except KeyError:
        raise TypeError(
            f"{type(command).__name__} is not a gimbal command. Legal commands: "
            f"{', '.join(sorted(cls.__name__ for cls in COMMAND_KINDS))}."
        ) from None


class RejectReason(str, Enum):
    """Why a command was refused. Counted per reason so a misbehaving sender is
    visible in the evidence rather than only in a total."""

    NOT_A_COMMAND = "not_a_command"
    BAD_SEQ_TYPE = "bad_seq_type"
    NEGATIVE_SEQ = "negative_seq"
    STALE_SEQ = "stale_seq"                 # seq <= the last accepted seq
    NON_FINITE_TIMESTAMP = "non_finite_timestamp"
    NEGATIVE_TIMESTAMP = "negative_timestamp"
    FUTURE_TIMESTAMP = "future_timestamp"
    NON_FINITE_RATE = "non_finite_rate"
    RATE_OUT_OF_RANGE = "rate_out_of_range"
    UNKNOWN_CAMERA = "unknown_camera"
    CAMERA_NOT_COMMANDABLE = "camera_not_commandable"
    NON_FINITE_FOV = "non_finite_fov"
    FOV_OUT_OF_ENVELOPE = "fov_out_of_envelope"
    FOV_NOT_A_PRESET = "fov_not_a_preset"


@dataclass(frozen=True)
class CommandRejected:
    """One refusal: the reason enum plus an actionable human-readable detail."""

    reason: RejectReason
    detail: str

    def __str__(self) -> str:
        return f"{self.reason.value}: {self.detail}"


def camera_name_for_id(camera_id: int) -> str | None:
    """Map the wire-level `camera_id` (1-based) to its frozen device name.

    Returns None for an id that names no camera; whether a named camera may be
    commanded is a separate, configuration-driven question (`fov_commandable`
    in config/sensors.yaml).
    """
    if isinstance(camera_id, bool) or not isinstance(camera_id, int):
        return None
    if not 1 <= camera_id <= len(dt.CAMERA_NAMES):
        return None
    return dt.CAMERA_NAMES[camera_id - 1]


def validate_envelope(command: Command, now_s: float,
                      last_accepted_seq: int | None) -> CommandRejected | None:
    """Checks every command kind must pass: sequence discipline and timestamp.

    Sequence numbers share one space across the single command stream, so a
    stale FOV command cannot slip in behind a newer movement command
    (latest-valid-command-wins, `requirements.md` §5.2).
    """
    kind = kind_of(command)
    seq = command.seq
    if isinstance(seq, bool) or not isinstance(seq, int):
        return CommandRejected(
            RejectReason.BAD_SEQ_TYPE,
            f"{kind} command seq must be an integer, got {seq!r}.",
        )
    if seq < 0:
        return CommandRejected(
            RejectReason.NEGATIVE_SEQ, f"{kind} command seq must not be negative ({seq}).",
        )
    if last_accepted_seq is not None and seq <= last_accepted_seq:
        return CommandRejected(
            RejectReason.STALE_SEQ,
            f"{kind} command seq {seq} is not newer than the last accepted seq "
            f"{last_accepted_seq}; the stream is latest-valid-command-wins and never "
            "replays a backlog.",
        )

    stamp = command.sim_timestamp
    if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
        return CommandRejected(
            RejectReason.NON_FINITE_TIMESTAMP,
            f"{kind} command sim_timestamp must be a finite simulation time, got {stamp!r}.",
        )
    if stamp < 0.0:
        return CommandRejected(
            RejectReason.NEGATIVE_TIMESTAMP,
            f"{kind} command sim_timestamp must not be negative ({stamp}).",
        )
    if stamp > now_s + FUTURE_TIMESTAMP_TOLERANCE_S:
        return CommandRejected(
            RejectReason.FUTURE_TIMESTAMP,
            f"{kind} command sim_timestamp {stamp:.6f} s is ahead of simulation time "
            f"{now_s:.6f} s; the reception timestamp is stamped by this controller.",
        )
    return None


def validate_movement(command: MovementCommand, pan_motor: MotorConfig,
                      tilt_motor: MotorConfig) -> CommandRejected | None:
    """Rate-envelope validation against the tower type's `rate_command_range` (`config/towers.yaml`).

    An out-of-range rate is **rejected, not clamped**. Clamping a demand the
    sender never made would hide a broken or mis-scaled tracker behind motion
    that looks reasonable; the previously accepted command stays in force and
    ages normally, so a sender that only ever sends out-of-range rates still
    decays to zero on the configured timeout.
    """
    for axis, rate, motor in (("pan", command.pan_rate_rad_s, pan_motor),
                              ("tilt", command.tilt_rate_rad_s, tilt_motor)):
        if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate):
            return CommandRejected(
                RejectReason.NON_FINITE_RATE,
                f"movement command {axis}_rate must be finite, got {rate!r}.",
            )
        if not motor.min_rate_rad_s <= rate <= motor.max_rate_rad_s:
            return CommandRejected(
                RejectReason.RATE_OUT_OF_RANGE,
                f"movement command {axis}_rate {float(rate):.6f} rad/s is outside the configured "
                f"rate_command_range (config/towers.yaml tower type) "
                f"[{motor.min_rate_rad_s:.6f}, {motor.max_rate_rad_s:.6f}] rad/s.",
            )
    return None


def resolve_fov(command: FovCommand,
                cameras: dict[str, CameraConfig]) -> FovSelection | CommandRejected:
    """Validate an FOV command and turn it into a device-level `FovSelection`.

    Mirrors the checks in `eo_acquisition.adapters.CameraFovAdapter` so an
    invalid selection is refused here, at the command boundary, instead of
    raising out of the device layer mid-step.
    """
    name = camera_name_for_id(command.camera_id)
    if name is None:
        return CommandRejected(
            RejectReason.UNKNOWN_CAMERA,
            f"fov command camera_id {command.camera_id!r} names no camera; legal ids are "
            f"1..{len(dt.CAMERA_NAMES)} for {list(dt.CAMERA_NAMES)}.",
        )
    if name not in cameras:
        return CommandRejected(
            RejectReason.UNKNOWN_CAMERA,
            f"fov command camera_id {command.camera_id} ({name}) is not on this tower; it carries "
            f"{list(cameras)}.",
        )
    camera = cameras[name]
    if not camera.fov_commandable:
        return CommandRejected(
            RejectReason.CAMERA_NOT_COMMANDABLE,
            f"fov command names camera_id {command.camera_id} ({name}), whose FOV is fixed for "
            "the whole run (config/sensors.yaml fov_commandable: false).",
        )

    fov = command.fov_rad
    if isinstance(fov, bool) or not isinstance(fov, (int, float)) or not math.isfinite(fov) or fov <= 0.0:
        return CommandRejected(
            RejectReason.NON_FINITE_FOV,
            f"fov command fov must be a finite positive angle in radians, got {fov!r}.",
        )
    if not camera.min_fov_rad <= fov <= camera.max_fov_rad:
        return CommandRejected(
            RejectReason.FOV_OUT_OF_ENVELOPE,
            f"fov command {math.degrees(fov):.3f} deg for {name} is outside its configured "
            f"[{math.degrees(camera.min_fov_rad):.3f}, {math.degrees(camera.max_fov_rad):.3f}] deg envelope.",
        )
    if not any(math.isclose(fov, preset, abs_tol=FOV_MATCH_TOLERANCE_RAD)
               for preset in camera.fov_presets_rad):
        return CommandRejected(
            RejectReason.FOV_NOT_A_PRESET,
            f"fov command {math.degrees(fov):.3f} deg for {name} is not one of its configured "
            f"presets {[round(math.degrees(preset), 3) for preset in camera.fov_presets_rad]} deg.",
        )
    return FovSelection(sim_time_s=command.sim_timestamp, camera_name=name, fov_rad=float(fov))
