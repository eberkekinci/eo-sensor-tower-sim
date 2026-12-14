'Local command sources for the EO gimbal command stream.'

from __future__ import annotations

import math
import socket
from dataclasses import dataclass
from typing import Any, Final, Protocol

from eo_acquisition import device_table as dt
from eo_acquisition.config_loader import AcquisitionConfig, CameraConfig

from .commands import CenterCommand, Command, FovCommand, MovementCommand, StopCommand


class CommandSource(Protocol):
    """Anything that can offer commands for the current simulation step."""

    def poll(self, now_s: float) -> list[Command]:
        ...


class SequenceCounter:
    """Monotonic sequence numbers for locally generated commands."""

    def __init__(self, start: int = 1) -> None:
        self._next = start

    def take(self) -> int:
        value = self._next
        self._next += 1
        return value

    @property
    def issued(self) -> int:
        return self._next - 1


# --------------------------------------------------------------------------
# Deterministic scripted scenario
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class ScenarioPhase:
    name: str
    start_s: float
    end_s: float
    watch: str                       # what a human should see during this phase


# The schedule is expressed in simulation time and is identical on every run.
# Phase boundaries are chosen so each safety behaviour is observable on its own:
# a phase never overlaps another phase's evidence.
PHASES: Final = (
    ScenarioPhase("startup_quiet", 0.0, 3.0,
                  "GUI CHECKPOINT 4: the head must be completely still. No command has been sent."),
    ScenarioPhase("active_tracking", 3.0, 9.0,
                  "steady pan-left and tilt-down, then the mirror image back. Every phase after "
                  "this one starts from a known pose, so no two safety behaviours overlap."),
    ScenarioPhase("command_loss", 9.0, 15.0,
                  "GUI CHECKPOINT 2: commands stop 1.5 s in. The head must COAST to a stop over "
                  "the configured decay, not halt instantly and not keep going."),
    ScenarioPhase("tilt_limit_max", 15.0, 21.0,
                  "GUI CHECKPOINT 1a: tilt driven into +60 deg. Watch it decelerate smoothly "
                  "through the last 5 deg, not slam and bounce."),
    ScenarioPhase("tilt_limit_min", 21.0, 28.0,
                  "GUI CHECKPOINT 1b: the same into -60 deg."),
    ScenarioPhase("pan_limit_max", 28.0, 36.0,
                  "GUI CHECKPOINT 1c: pan driven into +180 deg."),
    ScenarioPhase("invalid_commands", 36.0, 44.0,
                  "a valid slow pan-right runs while malformed commands are injected. Motion must "
                  "stay perfectly smooth: every bad command is refused, none reaches the motors."),
    ScenarioPhase("fov_presets", 44.0, 50.0,
                  "Each commandable camera steps through its FOV presets. Fixed cameras must never change."),
    ScenarioPhase("center", 50.0, 58.0,
                  "GUI CHECKPOINT 3: a single center command. The head must slew under control to "
                  "boresight-forward and horizontal, then stop."),
    ScenarioPhase("stop_command", 58.0, 64.0,
                  "a short pan, then a stop command zeroes the commanded rate."),
    ScenarioPhase("quiet_tail", 64.0, math.inf,
                  "no commands; the head stays where it is."),
)

SCENARIO_DURATION_S: Final = 68.0

# Rates used by the scenario. All well inside the tower type's rate_command_range (config/towers.yaml).
TRACKING_PAN_RATE: Final = 0.35
TRACKING_TILT_RATE: Final = 0.10
COMMAND_LOSS_RATE: Final = 0.60
COMMAND_LOSS_DRIVE_S: Final = 1.5      # commands stop this far into the phase
LIMIT_DRIVE_TILT_RATE: Final = 0.60
LIMIT_DRIVE_PAN_RATE: Final = 1.00
RECOVERY_PAN_RATE: Final = -0.30
STOP_PHASE_PAN_RATE: Final = 0.30
STOP_PHASE_DRIVE_S: Final = 1.5
INVALID_COMMAND_INTERVAL_S: Final = 0.6
FOV_PRESET_INTERVAL_S: Final = 1.0


def _deg(rad: float) -> float:
    """Degrees rounded to 1e-6, so configured whole degrees come back exactly."""
    return round(math.degrees(rad), 6)


def _not_a_preset_rad(camera: CameraConfig) -> float:
    """Halfway between the first two presets (inside the envelope, not a preset)."""
    presets = camera.fov_presets_rad
    low, high = (presets[0], presets[1]) if len(presets) > 1 else (camera.min_fov_rad, presets[0] if presets else camera.max_fov_rad)
    return math.radians((_deg(low) + _deg(high)) / 2.0)


def _above_envelope_rad(camera: CameraConfig) -> float:
    """Five degrees above the camera's FOV envelope."""
    return math.radians(_deg(camera.max_fov_rad) + 5.0)


def phase_at(now_s: float) -> ScenarioPhase:
    for phase in PHASES:
        if phase.start_s <= now_s < phase.end_s:
            return phase
    return PHASES[-1]


class ScriptedScenario:
    'The deterministic local test function driving every EO behaviour.'

    def __init__(self, config: AcquisitionConfig) -> None:
        self.config = config
        self.seq = SequenceCounter()
        self._fired: set[str] = set()          # one-shot markers, keyed by name
        self._invalid_index = 0
        self._fov_index = 0
        self.injected_invalid = 0
        self.last_command_sim_time: float | None = None

    def _once(self, marker: str) -> bool:
        """True the first time a one-shot event is reached, False afterwards."""
        if marker in self._fired:
            return False
        self._fired.add(marker)
        return True

    def _movement(self, now_s: float, pan: float, tilt: float) -> MovementCommand:
        self.last_command_sim_time = now_s
        return MovementCommand(now_s, self.seq.take(), pan, tilt)

    def _invalid_commands(self, now_s: float) -> list[Command]:
        """One malformed command per slot, cycling through every refusal class."""
        fixed = self._fixed_target()
        zoom = self._zoom_target()
        reference = next(iter(self.config.cameras.values()))
        valid_fov = (reference.fov_presets_rad[0] if reference.fov_presets_rad
                     else reference.initial_fov_rad)
        builders = (
            lambda: MovementCommand(now_s, self.seq.take(), math.nan, 0.0),
            lambda: MovementCommand(now_s, self.seq.take(), math.inf, 0.0),
            lambda: MovementCommand(now_s, self.seq.take(), 99.0, 0.0),
            lambda: MovementCommand(now_s, self.seq.take(), 0.0, -99.0),
            # Stale: a sequence number well behind what has already been accepted.
            lambda: MovementCommand(now_s, max(0, self.seq.issued - 20), 0.9, 0.0),
            # Timestamped in the future: a sender clock error, never fresh.
            lambda: MovementCommand(now_s + 1.0, self.seq.take(), 0.9, 0.0),
            lambda: MovementCommand(now_s, -1, 0.9, 0.0),
            # A fixed camera (or one this tower does not carry) never changes. A tower
            # that carries all three cameras, all zoomable, has no such camera.
            *([lambda: FovCommand(now_s, self.seq.take(), *fixed)] if fixed else []),
            lambda: FovCommand(now_s, self.seq.take(), 9, valid_fov),
            # Inside the envelope but not a configured preset.
            lambda: FovCommand(now_s, self.seq.take(), zoom.camera_id, _not_a_preset_rad(zoom)),
            lambda: FovCommand(now_s, self.seq.take(), zoom.camera_id, _above_envelope_rad(zoom)),
        )
        if self._invalid_index >= len(builders):
            return []
        builder = builders[self._invalid_index]
        self._invalid_index += 1
        self.injected_invalid += 1
        return [builder()]

    def _fixed_target(self) -> tuple[int, float] | None:
        """The lowest-id carried fixed camera, else the lowest catalog id not carried,
        else None (the tower carries every camera and all of them zoom)."""
        for camera in self.config.cameras.values():
            if not camera.fov_commandable:
                return camera.camera_id, camera.initial_fov_rad
        carried = {camera.camera_id for camera in self.config.cameras.values()}
        missing = set(range(1, len(dt.CAMERA_NAMES) + 1)) - carried
        return (min(missing), math.radians(8.0)) if missing else None

    def _zoom_target(self) -> CameraConfig:
        """The lowest-id commandable camera, else the lowest-id carried camera."""
        return next((camera for camera in self.config.cameras.values() if camera.fov_commandable),
                    next(iter(self.config.cameras.values())))

    def _fov_commands(self, now_s: float) -> list[Command]:
        """Step every commandable camera through its configured presets."""
        commands: list[Command] = []
        for camera in self.config.cameras.values():
            if not camera.fov_commandable:
                continue
            presets = camera.fov_presets_rad
            commands.append(FovCommand(now_s, self.seq.take(), camera.camera_id,
                                       presets[self._fov_index % len(presets)]))
        self._fov_index += 1
        return commands

    def poll(self, now_s: float) -> list[Command]:
        phase = phase_at(now_s)
        elapsed = now_s - phase.start_s

        if phase.name == "startup_quiet" or phase.name == "quiet_tail":
            return []
        if phase.name == "active_tracking":
            # Out and back, so the phase ends near zero pan and tilt. The command
            # loss that follows must be observed far from a joint limit: limit
            # shaping would otherwise reduce the rate at the same time as the
            # decay and neither behaviour could be read from the motion.
            outbound = elapsed < (phase.end_s - phase.start_s) / 2.0
            direction = 1.0 if outbound else -1.0
            return [self._movement(now_s, direction * TRACKING_PAN_RATE,
                                   direction * TRACKING_TILT_RATE)]
        if phase.name == "command_loss":
            if elapsed <= COMMAND_LOSS_DRIVE_S:
                return [self._movement(now_s, COMMAND_LOSS_RATE, 0.0)]
            return []                                   # the command loss itself
        if phase.name == "tilt_limit_max":
            return [self._movement(now_s, 0.0, LIMIT_DRIVE_TILT_RATE)]
        if phase.name == "tilt_limit_min":
            return [self._movement(now_s, 0.0, -LIMIT_DRIVE_TILT_RATE)]
        if phase.name == "pan_limit_max":
            return [self._movement(now_s, LIMIT_DRIVE_PAN_RATE, 0.0)]
        if phase.name == "invalid_commands":
            commands: list[Command] = [self._movement(now_s, RECOVERY_PAN_RATE, 0.0)]
            slot = int(elapsed / INVALID_COMMAND_INTERVAL_S)
            if self._once(f"invalid_{slot}"):
                commands += self._invalid_commands(now_s)
            return commands
        if phase.name == "fov_presets":
            slot = int(elapsed / FOV_PRESET_INTERVAL_S)
            return self._fov_commands(now_s) if self._once(f"fov_{slot}") else []
        if phase.name == "center":
            return [CenterCommand(now_s, self.seq.take())] if self._once("center") else []
        if phase.name == "stop_command":
            if elapsed <= STOP_PHASE_DRIVE_S:
                return [self._movement(now_s, STOP_PHASE_PAN_RATE, 0.0)]
            return [StopCommand(now_s, self.seq.take())] if self._once("stop") else []
        return []


# --------------------------------------------------------------------------
# Keyboard
# --------------------------------------------------------------------------

KEYBOARD_HELP: Final = """Keyboard command source (click the 3D view first):
  arrow left / right : pan  +/-        arrow up / down : tilt up / down
  C : center          S or space : stop
  1 / 2 : next FOV preset of camera 1 / 2 (when the tower carries it)
Release the keys to send nothing: the commanded rate then decays to zero on the
configured timeout, which is the fail-safe doing its job."""


class KeyboardSource:
    """Manual driving from the Webots GUI.

    A movement command is emitted on every step a direction key is held, so
    releasing the keys *stops sending commands* rather than sending zero. That
    exercises the real fail-safe path instead of hiding it behind an explicit
    zero-rate command.
    """

    KEY_LEFT: Final = 314
    KEY_RIGHT: Final = 316
    KEY_UP: Final = 315
    KEY_DOWN: Final = 317
    MAX_KEYS_PER_STEP: Final = 8

    def __init__(self, keyboard: Any, config: AcquisitionConfig,
                 pan_rate: float = 0.4, tilt_rate: float = 0.25) -> None:
        self.keyboard = keyboard
        self.config = config
        self.pan_rate = pan_rate
        self.tilt_rate = tilt_rate
        self.seq = SequenceCounter()
        self._fov_index = {camera.camera_id: 0 for camera in config.cameras.values()}

    def _pressed(self) -> set[int]:
        """Drain the key buffer; Webots reports one key per `getKey()` call."""
        keys: set[int] = set()
        for _ in range(self.MAX_KEYS_PER_STEP):
            key = self.keyboard.getKey()
            if key == -1:
                break
            keys.add(key)
        return keys

    def poll(self, now_s: float) -> list[Command]:
        # Webots ORs modifier bits above bit 16 into the key code, so the key
        # itself is the low half; without masking, a held shift or control would
        # silently stop matching.
        keys = {key & 0xFFFF for key in self._pressed()}
        letters = {chr(key).upper() for key in keys if 0 < key < 128}
        commands: list[Command] = []

        if "C" in letters:
            commands.append(CenterCommand(now_s, self.seq.take()))
        if "S" in letters or " " in letters:
            commands.append(StopCommand(now_s, self.seq.take()))
        for camera in self.config.cameras.values():
            camera_id = camera.camera_id
            if camera.fov_commandable and str(camera_id) in letters:
                presets = camera.fov_presets_rad
                index = self._fov_index[camera_id] = (self._fov_index[camera_id] + 1) % len(presets)
                commands.append(FovCommand(now_s, self.seq.take(), camera_id, presets[index]))

        pan = (self.pan_rate if self.KEY_LEFT in keys else 0.0) +\
              (-self.pan_rate if self.KEY_RIGHT in keys else 0.0)
        tilt = (-self.tilt_rate if self.KEY_UP in keys else 0.0) +\
               (self.tilt_rate if self.KEY_DOWN in keys else 0.0)
        if pan or tilt:
            commands.append(MovementCommand(now_s, self.seq.take(), pan, tilt))
        return commands


# --------------------------------------------------------------------------
# Minimal local UDP test tool
# --------------------------------------------------------------------------

DEFAULT_SOCKET_HOST: Final = "127.0.0.1"
DEFAULT_SOCKET_PORT: Final = 5800

SOCKET_USAGE: Final = """Local UDP command test tool (loopback only, separate from the
binary production transport). One command per datagram, plain text:
  MOVE <seq> <pan_rate_rad_s> <tilt_rate_rad_s>
  STOP <seq>
  CENTER <seq>
  FOV <seq> <camera_id> <fov_deg>"""


class SocketParseError(ValueError):
    """Raised for a datagram that is not a well-formed command line."""


def parse_command_line(line: str, now_s: float) -> Command:
    """Parse one datagram into a command, stamped with the reception time.

    The sender's `seq` is honoured verbatim -- that is the point of the tool:
    a replayed or out-of-order sequence number must be refused by the safety
    layer, not silently repaired here. The *timestamp*, however, is always the
    controller's reception time (`docs/reference/requirements.md` §5.1).
    """
    parts = line.split()
    if not parts:
        raise SocketParseError("empty datagram.")
    verb = parts[0].upper()
    try:
        if verb == "MOVE" and len(parts) == 4:
            return MovementCommand(now_s, int(parts[1]), float(parts[2]), float(parts[3]))
        if verb == "STOP" and len(parts) == 2:
            return StopCommand(now_s, int(parts[1]))
        if verb == "CENTER" and len(parts) == 2:
            return CenterCommand(now_s, int(parts[1]))
        if verb == "FOV" and len(parts) == 4:
            return FovCommand(now_s, int(parts[1]), int(parts[2]), math.radians(float(parts[3])))
    except ValueError as error:
        raise SocketParseError(f"{line.strip()!r}: {error}") from error
    raise SocketParseError(f"{line.strip()!r} is not a known command. {SOCKET_USAGE}")


class LocalSocketSource:
    'Nonblocking loopback UDP source for manual and external-sender testing.'

    MAX_DATAGRAMS_PER_STEP: Final = 32
    MAX_DATAGRAM_BYTES: Final = 512

    def __init__(self, host: str = DEFAULT_SOCKET_HOST, port: int = DEFAULT_SOCKET_PORT) -> None:
        if host not in ("127.0.0.1", "localhost", "::1"):
            raise ValueError(
                f"the local socket test tool binds loopback only, got host {host!r}. "
                "Use the production network command channel for non-loopback traffic."
            )
        self.host = host
        self.port = port
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.socket.bind((host, port))
        self.received = 0
        self.malformed = 0
        self.last_error: str | None = None

    def poll(self, now_s: float) -> list[Command]:
        commands: list[Command] = []
        for _ in range(self.MAX_DATAGRAMS_PER_STEP):
            try:
                data, _address = self.socket.recvfrom(self.MAX_DATAGRAM_BYTES)
            except BlockingIOError:
                break
            except OSError as error:                     # never kill the sim loop
                self.last_error = str(error)
                break
            self.received += 1
            try:
                commands.append(parse_command_line(data.decode("utf-8", "replace"), now_s))
            except SocketParseError as error:
                self.malformed += 1
                self.last_error = str(error)
        return commands

    def close(self) -> None:
        self.socket.close()
