"""Validated, explicit timing-profile selection for the current operator world.

The baseline device files remain the authoritative 25 fps configuration.  A
non-default profile is an in-memory overlay, selected by a normal controller
argument carried in the generated runtime world; no user environment variable
can silently change the simulation grid.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

TIMING_PROFILES_FILE = "config/timing_profiles.yaml"
TIMING_PROFILE_ARGUMENT = "--timing-profile="


class TimingProfileError(ValueError):
    """The timing profile document or selection is invalid."""


@dataclass(frozen=True)
class TimingProfile:
    name: str
    description: str
    basic_time_step_ms: int
    camera_period_ms: int
    imu_period_ms: int
    position_sensor_period_ms: int
    lrf_period_ms: int
    realtime_pacing_step_period_ns: int
    emitter_latency_steps: int
    emitter_min_spacing_ms: float

    @property
    def camera_rate_hz(self) -> float:
        return 1000.0 / self.camera_period_ms

    @property
    def imu_rate_hz(self) -> float:
        return 1000.0 / self.imu_period_ms

    @property
    def lrf_rate_hz(self) -> float:
        return 1000.0 / self.lrf_period_ms


def _positive_int(mapping: Mapping[str, Any], key: str, context: str) -> int:
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise TimingProfileError(f"{context}.{key} must be a positive integer, got {value!r}.")
    return value


def _build_profile(name: str, raw: Mapping[str, Any]) -> TimingProfile:
    context = f"timing_profiles.profiles.{name}"
    description = raw.get("description")
    if not isinstance(description, str) or not description.strip():
        raise TimingProfileError(f"{context}.description must be a non-empty string.")
    step_ms = _positive_int(raw, "basic_time_step_ms", context)
    camera_ms = _positive_int(raw, "camera_period_ms", context)
    imu_ms = _positive_int(raw, "imu_period_ms", context)
    positions_ms = _positive_int(raw, "position_sensor_period_ms", context)
    lrf_ms = _positive_int(raw, "lrf_period_ms", context)
    pacing_ns = _positive_int(raw, "realtime_pacing_step_period_ns", context)
    latency_steps = _positive_int(raw, "emitter_latency_steps", context)
    spacing = raw.get("emitter_min_spacing_ms")
    if isinstance(spacing, bool) or not isinstance(spacing, (int, float)) or spacing <= 0:
        raise TimingProfileError(
            f"{context}.emitter_min_spacing_ms must be positive, got {spacing!r}.")
    spacing_ms = float(spacing)

    for key, period_ms in (
        ("camera_period_ms", camera_ms),
        ("imu_period_ms", imu_ms),
        ("position_sensor_period_ms", positions_ms),
        ("lrf_period_ms", lrf_ms),
    ):
        if period_ms % step_ms:
            raise TimingProfileError(
                f"{context}.{key} ({period_ms} ms) is not a whole multiple of "
                f"basic_time_step_ms ({step_ms} ms).")
    if pacing_ns != step_ms * 1_000_000:
        raise TimingProfileError(
            f"{context}.realtime_pacing_step_period_ns ({pacing_ns}) must equal "
            f"basic_time_step_ms ({step_ms}) expressed in nanoseconds.")
    if spacing_ms >= step_ms:
        raise TimingProfileError(
            f"{context}.emitter_min_spacing_ms ({spacing_ms}) must be below the "
            f"{step_ms} ms simulation step so a backlog can drain.")
    if abs(spacing_ms - 0.75 * step_ms) > 1e-9:
        raise TimingProfileError(
            f"{context}.emitter_min_spacing_ms must be exactly 0.75x the step "
            "to retain the paced-emitter stacked-pair guarantee.")

    return TimingProfile(
        name=name,
        description=description.strip(),
        basic_time_step_ms=step_ms,
        camera_period_ms=camera_ms,
        imu_period_ms=imu_ms,
        position_sensor_period_ms=positions_ms,
        lrf_period_ms=lrf_ms,
        realtime_pacing_step_period_ns=pacing_ns,
        emitter_latency_steps=latency_steps,
        emitter_min_spacing_ms=spacing_ms,
    )


def load_timing_profiles(project_root: Path) -> tuple[str, dict[str, TimingProfile]]:
    import yaml

    path = Path(project_root) / TIMING_PROFILES_FILE
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except FileNotFoundError as error:
        raise TimingProfileError(f"Missing timing-profile configuration: {path}") from error
    try:
        root = document["timing_profiles"]
        default = root["default"]
        raw_profiles = root["profiles"]
    except (KeyError, TypeError) as error:
        raise TimingProfileError(
            f"{TIMING_PROFILES_FILE} must define timing_profiles.default and profiles.") from error
    if not isinstance(default, str) or not default:
        raise TimingProfileError("timing_profiles.default must be a non-empty profile name.")
    if not isinstance(raw_profiles, Mapping) or not raw_profiles:
        raise TimingProfileError("timing_profiles.profiles must be a non-empty mapping.")
    profiles: dict[str, TimingProfile] = {}
    for name, raw in raw_profiles.items():
        if not isinstance(name, str) or not name or not isinstance(raw, Mapping):
            raise TimingProfileError("Each timing profile needs a non-empty name and mapping.")
        profiles[name] = _build_profile(name, raw)
    if default not in profiles:
        raise TimingProfileError(
            f"timing_profiles.default selects {default!r}, which is not defined.")
    return default, profiles


def load_timing_profile(project_root: Path, name: str | None = None) -> TimingProfile:
    default, profiles = load_timing_profiles(project_root)
    selected = default if name is None else name
    try:
        return profiles[selected]
    except KeyError:
        raise TimingProfileError(
            f"Unknown timing profile {selected!r}; choose one of: {', '.join(profiles)}.") from None


def timing_profile_name_from_argv(arguments: Sequence[str]) -> str | None:
    """Read one ``--timing-profile=<name>`` controller argument."""
    values = [arg[len(TIMING_PROFILE_ARGUMENT):] for arg in arguments
              if arg.startswith(TIMING_PROFILE_ARGUMENT)]
    if len(values) > 1:
        raise TimingProfileError("--timing-profile may be supplied only once.")
    if values and not values[0]:
        raise TimingProfileError("--timing-profile requires a non-empty name.")
    return values[0] if values else None
