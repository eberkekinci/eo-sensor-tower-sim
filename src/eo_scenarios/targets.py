'Strict, Webots-free loader and evaluator for configured EO targets.'

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Final, Mapping

import yaml

from .validation import ScenarioConfigError, _finite, _mapping, _positive, _sequence, _vec3

DEFAULT_SCENARIO: Final = "multi_drone"
SCENARIO_NAME: Final = re.compile(r"^[a-z][a-z0-9_]*$")
TARGET_ROOTS: Final = {"air_targets": "aircraft", "ground_targets": "ground_vehicle"}

#: Supported analytic motion modes. Adding one means adding a branch in
#: `_position_at` and a validated parameter block in `_motion`; nothing else in
#: the project needs to change. See docs/tutorials/create-a-world.md.
AIR_MOTION_MODES: Final = ("orbit", "linear_pass", "weave", "dive_run", "hover")
GROUND_MOTION_MODES: Final = ("ground_shuttle",)
MOTION_MODES: Final = AIR_MOTION_MODES + GROUND_MOTION_MODES

#: Standard gravity, used only to turn lateral acceleration into a bank angle.
#: This is a visual/attitude convention, not a flight-dynamics model.
G_M_S2: Final = 9.80665

Vec3 = tuple[float, float, float]


def _smoothstep(fraction: float) -> float:
    """Ease a leg so acceleration is finite at both ends.

    A leg flown at constant velocity would need infinite acceleration at each
    endpoint, which looks wrong in the GUI and produces a bank/pitch
    discontinuity in the derived attitude. `3f^2 - 2f^3` has zero derivative at
    f=0 and f=1, so the aircraft eases in and out. Peak speed is 1.5x the leg
    average, which is why the configuration documents `speed_m_s` as an average.
    """
    clamped = min(max(fraction, 0.0), 1.0)
    return clamped*clamped*(3.0-2.0*clamped)


def _smoothstep_speed_fraction(fraction: float) -> float:
    """`f(1-f)`: the shape of the smoothstep's own speed profile, peaking at 0.25."""
    clamped = min(max(fraction, 0.0), 1.0)
    return clamped*(1.0-clamped)


def _lerp(start: Vec3, end: Vec3, fraction: float) -> Vec3:
    return tuple(a + fraction*(b-a) for a, b in zip(start, end))  # type: ignore[return-value]


def _distance(start: Vec3, end: Vec3) -> float:
    return math.dist(start, end)


@dataclass(frozen=True)
class AttitudeLimits:
    max_bank_rad: float
    max_pitch_rad: float
    diff_dt_s: float
    min_airspeed_m_s: float

    def authority(self, speed_m_s: float) -> float:
        """How much of the derived attitude to apply at this airspeed, in [0, 1].

        Flight-path angle and bank are ratios of velocity and acceleration
        components. Near zero airspeed both ratios are dominated by whichever
        component happens to be least small, so an aircraft easing through a
        track reversal at 1 m/s reports a 40-degree dive it is not in. Fading
        attitude out below a minimum airspeed states the real constraint --
        below flying speed there is no meaningful flight-path angle -- instead
        of hiding the artifact behind a clamp.
        """
        if speed_m_s >= self.min_airspeed_m_s:
            return 1.0
        return (speed_m_s/self.min_airspeed_m_s)**2


@dataclass(frozen=True)
class Motion:
    """One validated analytic motion law. Parameters are mode-specific."""

    mode: str
    params: Mapping[str, Any]


@dataclass(frozen=True)
class TargetState:
    """A complete Supervisor-writable pose plus the derivatives behind it."""

    position_m: Vec3
    yaw_rad: float
    pitch_rad: float
    bank_rad: float
    velocity_m_s: Vec3
    speed_m_s: float

    def axis_angle(self) -> tuple[float, float, float, float]:
        'Webots `rotation` field for this attitude, as [x, y, z, angle].'
        half_yaw, half_pitch, half_bank = self.yaw_rad/2.0, self.pitch_rad/2.0, self.bank_rad/2.0
        cy, sy = math.cos(half_yaw), math.sin(half_yaw)
        cp, sp = math.cos(half_pitch), math.sin(half_pitch)
        cb, sb = math.cos(half_bank), math.sin(half_bank)
        # q = qz(yaw) * qy(pitch) * qx(bank)
        w = cy*cp*cb + sy*sp*sb
        x = cy*cp*sb - sy*sp*cb
        y = cy*sp*cb + sy*cp*sb
        z = sy*cp*cb - cy*sp*sb
        norm = math.sqrt(w*w + x*x + y*y + z*z)
        if norm == 0.0:  # unreachable for a unit quaternion; guard the divide anyway
            return 0.0, 0.0, 1.0, 0.0
        w, x, y, z = w/norm, x/norm, y/norm, z/norm
        angle = 2.0*math.acos(min(max(w, -1.0), 1.0))
        sin_half = math.sqrt(max(0.0, 1.0-w*w))
        if sin_half < 1e-12:
            # Identity rotation. Webots rejects a zero axis, so name one.
            return 0.0, 0.0, 1.0, 0.0
        return x/sin_half, y/sin_half, z/sin_half, angle


@dataclass(frozen=True)
class FleetMember:
    member_id: str
    def_name: str
    description: str
    target_type: str
    motion: Motion
    limits: AttitudeLimits

    def position_at(self, time_s: float) -> Vec3:
        return _position_at(self.motion, time_s)

    def state_at(self, time_s: float) -> TargetState:
        """Position plus attitude derived from the path at ``time_s``.

        Central differences keep the estimate centred on the sample instead of
        lagging it by a step, which matters at 130 m/s where a one-step offset
        is over a metre.
        """
        dt = self.limits.diff_dt_s
        here = self.position_at(time_s)
        before = self.position_at(time_s-dt)
        after = self.position_at(time_s+dt)
        velocity: Vec3 = tuple((a-b)/(2.0*dt) for a, b in zip(after, before))  # type: ignore[assignment]
        acceleration: Vec3 = tuple((a - 2.0*h + b)/(dt*dt)
                                   for a, h, b in zip(after, here, before))  # type: ignore[assignment]
        speed = math.sqrt(sum(component*component for component in velocity))

        if self.target_type == "ground_vehicle":
            return TargetState(
                here, self.motion.params["heading_rad"], 0.0, 0.0, velocity, speed)

        ground_speed = math.hypot(velocity[0], velocity[1])
        # Below this the velocity direction is numerical noise; hold wings level
        # and nose along +X rather than letting the model spin on rounding.
        if speed < 1e-6:
            return TargetState(here, 0.0, 0.0, 0.0, velocity, speed)
        yaw = math.atan2(velocity[1], velocity[0]) if ground_speed > 1e-9 else 0.0
        # Flight-path angle is positive climbing; positive pitch is nose down.
        pitch = -math.atan2(velocity[2], ground_speed) if ground_speed > 1e-9 else\
            (-math.pi/2.0 if velocity[2] > 0.0 else math.pi/2.0)
        authority = self.limits.authority(speed)
        pitch *= authority
        pitch = max(-self.limits.max_pitch_rad, min(self.limits.max_pitch_rad, pitch))

        # Bank from the component of acceleration along the body's left axis.
        # In a coordinated left turn the acceleration points left (+Y body) and
        # the aircraft rolls left, which is a NEGATIVE rotation about body +X.
        left_x, left_y = -math.sin(yaw), math.cos(yaw)
        lateral = acceleration[0]*left_x + acceleration[1]*left_y
        bank = -math.atan2(lateral, G_M_S2)*authority
        bank = max(-self.limits.max_bank_rad, min(self.limits.max_bank_rad, bank))
        return TargetState(here, yaw, pitch, bank, velocity, speed)


@dataclass(frozen=True)
class Fleet:
    schema_version: int
    duration_s: float
    members: tuple[FleetMember, ...]
    target_type: str

    def member(self, member_id: str) -> FleetMember:
        for candidate in self.members:
            if candidate.member_id == member_id:
                return candidate
        raise KeyError(member_id)


# ---------------------------------------------------------------------------
# Motion laws
# ---------------------------------------------------------------------------

def _position_at(motion: Motion, time_s: float) -> Vec3:
    params = motion.params
    if motion.mode == "hover":
        centre: Vec3 = params["position_m"]
        amplitude, period = params["bob_amplitude_m"], params["bob_period_s"]
        if amplitude == 0.0:
            return centre
        return (centre[0], centre[1],
                centre[2] + amplitude*math.sin(2.0*math.pi*time_s/period))

    if motion.mode == "orbit":
        centre = params["center_m"]
        radius, altitude, speed = params["radius_m"], params["altitude_m"], params["speed_m_s"]
        rate = speed/radius * (1.0 if params["direction"] == "ccw" else -1.0)
        angle = params["phase_rad"] + rate*time_s
        return (centre[0] + radius*math.cos(angle),
                centre[1] + radius*math.sin(angle),
                centre[2] + altitude)

    if motion.mode in {"linear_pass", "weave", "ground_shuttle"}:
        start, end = params["start_m"], params["end_m"]
        leg_s, dwell_s = params["leg_s"], params["dwell_s"]
        cycle = 2.0*(leg_s + dwell_s)
        phase = time_s % cycle
        # `fraction` is progress along the current leg; it is also what scales
        # the weave envelope below, so the two cannot get out of step.
        if phase < leg_s:
            fraction = phase/leg_s
            base = _lerp(start, end, _smoothstep(fraction))
        elif phase < leg_s + dwell_s:
            fraction, base = 1.0, end
        elif phase < 2.0*leg_s + dwell_s:
            fraction = (phase-leg_s-dwell_s)/leg_s
            base = _lerp(end, start, _smoothstep(fraction))
        else:
            fraction, base = 1.0, start
        if motion.mode in {"linear_pass", "ground_shuttle"}:
            return base
        # Weave: displace laterally in the horizontal plane normal to the track,
        # and vertically, on deliberately non-commensurate periods so the
        # combined path does not repeat within a traverse.
        #
        # ENVELOPE. The jink is scaled by 4f(1-f), which is the smoothstep's own
        # speed profile normalised to a [0, 1] peak at mid-leg. Without it the
        # aircraft keeps bobbing while the base track is parked at a leg end or
        # easing through zero speed, and a pure vertical velocity with no
        # horizontal component is a 90-degree flight-path angle: the model pitches
        # to vertical for a few steps at every reversal and pins the pitch clamp.
        # Tying jink amplitude to airspeed is also the physically honest reading
        # -- control authority scales with airspeed -- so `*_amplitude_m` is the
        # PEAK deflection at mid-leg, not a constant one.
        envelope = 4.0*_smoothstep_speed_fraction(fraction)
        track_x, track_y = end[0]-start[0], end[1]-start[1]
        track_len = math.hypot(track_x, track_y)
        if track_len < 1e-9:
            normal_x, normal_y = 0.0, 0.0
        else:
            normal_x, normal_y = -track_y/track_len, track_x/track_len
        lateral = envelope*params["lateral_amplitude_m"]*math.sin(2.0*math.pi*time_s/params["lateral_period_s"])
        vertical = envelope*params["vertical_amplitude_m"]*math.sin(2.0*math.pi*time_s/params["vertical_period_s"])
        return (base[0] + normal_x*lateral, base[1] + normal_y*lateral, base[2] + vertical)

    if motion.mode == "dive_run":
        perch, pullout = params["perch_m"], params["pullout_m"]
        dive_s, egress_s = params["dive_s"], params["egress_s"]
        hold_perch_s, hold_pullout_s = params["hold_perch_s"], params["hold_pullout_s"]
        cycle = hold_perch_s + dive_s + hold_pullout_s + egress_s
        phase = time_s % cycle
        if phase < hold_perch_s:
            return perch
        phase -= hold_perch_s
        if phase < dive_s:
            return _lerp(perch, pullout, _smoothstep(phase/dive_s))
        phase -= dive_s
        if phase < hold_pullout_s:
            return pullout
        phase -= hold_pullout_s
        return _lerp(pullout, perch, _smoothstep(phase/egress_s))

    raise ScenarioConfigError(f"unsupported motion mode {motion.mode!r}.")


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------

def _motion(raw: Mapping[str, Any], path: str, source: str, target_type: str) -> Motion:
    mode = raw.get("mode")
    allowed_modes = (AIR_MOTION_MODES if target_type == "aircraft"
                     else GROUND_MOTION_MODES)
    if mode not in allowed_modes:
        raise ScenarioConfigError(
            f"{source}: {path}.mode must be one of {', '.join(allowed_modes)}; got {mode!r}.")

    if mode == "hover":
        amplitude = _finite(raw.get("bob_amplitude_m", 0.0), f"{path}.bob_amplitude_m")
        if amplitude < 0.0:
            raise ScenarioConfigError(f"{source}: {path}.bob_amplitude_m must not be negative.")
        period = _positive(raw.get("bob_period_s", 1.0), f"{path}.bob_period_s")
        return Motion(mode, {"position_m": _vec3(raw.get("position_m"), f"{path}.position_m"),
                             "bob_amplitude_m": amplitude, "bob_period_s": period})

    if mode == "orbit":
        direction = raw.get("direction", "ccw")
        if direction not in {"cw", "ccw"}:
            raise ScenarioConfigError(f"{source}: {path}.direction must be cw or ccw.")
        altitude = _positive(raw.get("altitude_m"), f"{path}.altitude_m")
        return Motion(mode, {"center_m": _vec3(raw.get("center_m"), f"{path}.center_m"),
                             "radius_m": _positive(raw.get("radius_m"), f"{path}.radius_m"),
                             "altitude_m": altitude,
                             "speed_m_s": _positive(raw.get("speed_m_s"), f"{path}.speed_m_s"),
                             "direction": direction,
                             "phase_rad": math.radians(_finite(raw.get("phase_deg", 0.0),
                                                               f"{path}.phase_deg"))})

    if mode in {"linear_pass", "weave", "ground_shuttle"}:
        start = _vec3(raw.get("start_m"), f"{path}.start_m")
        end = _vec3(raw.get("end_m"), f"{path}.end_m")
        speed = _positive(raw.get("speed_m_s"), f"{path}.speed_m_s")
        length = _distance(start, end)
        if length <= 0.0:
            raise ScenarioConfigError(f"{source}: {path}.start_m and end_m must differ.")
        dwell = _finite(raw.get("dwell_s", 0.0), f"{path}.dwell_s")
        if dwell < 0.0:
            raise ScenarioConfigError(f"{source}: {path}.dwell_s must not be negative.")
        params: dict[str, Any] = {"start_m": start, "end_m": end, "leg_s": length/speed,
                                  "dwell_s": dwell}
        if mode == "ground_shuttle":
            if start[2] < 0.0 or end[2] < 0.0:
                raise ScenarioConfigError(
                    f"{source}: {path} ground heights must not be negative.")
            horizontal_length = math.hypot(end[0] - start[0], end[1] - start[1])
            if horizontal_length <= 0.0 or abs(end[2] - start[2]) > 1e-9:
                raise ScenarioConfigError(
                    f"{source}: {path} ground shuttle must be level with horizontal travel.")
            params["heading_rad"] = math.atan2(end[1] - start[1], end[0] - start[0])
        if mode == "weave":
            for key in ("lateral_amplitude_m", "vertical_amplitude_m"):
                value = _finite(raw.get(key), f"{path}.{key}")
                if value < 0.0:
                    raise ScenarioConfigError(f"{source}: {path}.{key} must not be negative.")
                params[key] = value
            for key in ("lateral_period_s", "vertical_period_s"):
                params[key] = _positive(raw.get(key), f"{path}.{key}")
        return Motion(mode, params)

    perch = _vec3(raw.get("perch_m"), f"{path}.perch_m")
    pullout = _vec3(raw.get("pullout_m"), f"{path}.pullout_m")
    length = _distance(perch, pullout)
    if length <= 0.0:
        raise ScenarioConfigError(f"{source}: {path}.perch_m and pullout_m must differ.")
    if pullout[2] <= 0.0 or perch[2] <= 0.0:
        raise ScenarioConfigError(f"{source}: {path} altitudes must stay above the ground plane.")
    if pullout[2] >= perch[2]:
        raise ScenarioConfigError(f"{source}: {path}.pullout_m must be below perch_m; a dive descends.")
    dive_speed = _positive(raw.get("dive_speed_m_s"), f"{path}.dive_speed_m_s")
    egress_speed = _positive(raw.get("egress_speed_m_s"), f"{path}.egress_speed_m_s")
    holds = {}
    for key in ("hold_perch_s", "hold_pullout_s"):
        value = _finite(raw.get(key, 0.0), f"{path}.{key}")
        if value < 0.0:
            raise ScenarioConfigError(f"{source}: {path}.{key} must not be negative.")
        holds[key] = value
    return Motion("dive_run", {"perch_m": perch, "pullout_m": pullout,
                               "dive_s": length/dive_speed, "egress_s": length/egress_speed,
                               **holds})


def build_fleet(document: Mapping[str, Any], source: str = "scenario") -> Fleet:
    present = [name for name in TARGET_ROOTS if name in document]
    if len(present) != 1:
        raise ScenarioConfigError(
            f"{source}: define exactly one of {', '.join(TARGET_ROOTS)}.")
    schema_root = present[0]
    target_type = TARGET_ROOTS[schema_root]
    root = _mapping(document.get(schema_root), schema_root)
    if root.get("schema_version") != 1:
        raise ScenarioConfigError(f"{source}: {schema_root}.schema_version must equal 1.")
    defaults = _mapping(root.get("defaults"), f"{schema_root}.defaults")
    duration_s = _positive(defaults.get("duration_s"), f"{schema_root}.defaults.duration_s")
    limits = AttitudeLimits(
        math.radians(_positive(defaults.get("max_bank_deg"), f"{schema_root}.defaults.max_bank_deg")),
        math.radians(_positive(defaults.get("max_pitch_deg"), f"{schema_root}.defaults.max_pitch_deg")),
        _positive(defaults.get("attitude_diff_dt_s"), f"{schema_root}.defaults.attitude_diff_dt_s"),
        _positive(defaults.get("attitude_min_airspeed_m_s"),
                  f"{schema_root}.defaults.attitude_min_airspeed_m_s"))
    if limits.max_bank_rad > math.pi/2.0 or limits.max_pitch_rad > math.pi/2.0:
        raise ScenarioConfigError(f"{source}: attitude limits must not exceed 90 degrees.")

    raw_fleet = _sequence(root.get("fleet"), f"{schema_root}.fleet")
    if not raw_fleet:
        raise ScenarioConfigError(f"{source}: {schema_root}.fleet must not be empty.")
    members: list[FleetMember] = []
    seen_ids: set[str] = set()
    seen_defs: set[str] = set()
    for index, item in enumerate(raw_fleet):
        path = f"{schema_root}.fleet[{index}]"
        raw = _mapping(item, path)
        member_id, def_name = raw.get("id"), raw.get("def")
        if not isinstance(member_id, str) or not member_id:
            raise ScenarioConfigError(f"{source}: {path}.id must be a non-empty string.")
        if not isinstance(def_name, str) or not def_name:
            raise ScenarioConfigError(f"{source}: {path}.def must be a non-empty string.")
        # Duplicates would make one entry silently unreachable: two members
        # sharing a DEF means the second overwrites the first every step.
        if member_id in seen_ids:
            raise ScenarioConfigError(f"{source}: duplicate fleet id {member_id!r}.")
        if def_name in seen_defs:
            raise ScenarioConfigError(f"{source}: duplicate fleet DEF {def_name!r}.")
        seen_ids.add(member_id)
        seen_defs.add(def_name)
        members.append(FleetMember(
            member_id, def_name, str(raw.get("description", "")), target_type,
            _motion(_mapping(raw.get("motion"), f"{path}.motion"),
                    f"{path}.motion", source, target_type), limits))
    return Fleet(1, duration_s, tuple(members), target_type)


def scenario_name_from_argv(arguments: list[str]) -> str:
    values = [item.split("=", 1)[1] for item in arguments
              if item.startswith("--scenario=")]
    if len(values) > 1:
        raise ScenarioConfigError("Specify --scenario only once.")
    name = values[0] if values else DEFAULT_SCENARIO
    if not SCENARIO_NAME.fullmatch(name):
        raise ScenarioConfigError(
            f"Scenario name {name!r} must contain lowercase letters, digits, and underscores.")
    return name


def load_fleet(project_root: Path, scenario_name: str = DEFAULT_SCENARIO) -> Fleet:
    if not SCENARIO_NAME.fullmatch(scenario_name):
        raise ScenarioConfigError(f"Invalid scenario name {scenario_name!r}.")
    from .paths import scenario_path
    try:
        path = scenario_path(project_root, scenario_name)
    except ValueError as error:
        raise ScenarioConfigError(str(error)) from error
    relative = path.relative_to(Path(project_root).resolve())
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ScenarioConfigError(f"Cannot read {path}: {error}") from error
    return build_fleet(_mapping(document, "document"), relative.as_posix())
