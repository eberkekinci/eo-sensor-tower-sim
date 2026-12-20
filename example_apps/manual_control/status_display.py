"""Bounded terminal presentation for the external manual-control console.

The TTY path owns an alternate screen: operator information is drawn once and
only the fixed status rows are rewritten.  The redirected-output path is plain
text and emits on significant state changes or a slow heartbeat.
"""
from __future__ import annotations

import math
import shutil
import sys
import time
from dataclasses import dataclass
from typing import Any, Callable, Sequence, TextIO


ENTER_SCREEN = "\x1b[?1049h\x1b[?25l\x1b[2J\x1b[H"
LEAVE_SCREEN = "\x1b[?25h\x1b[?1049l"
RESET = "\x1b[0m"
BOLD = "\x1b[1m"
DIM = "\x1b[2m"
CYAN = "\x1b[36m"
GREEN = "\x1b[32m"
YELLOW = "\x1b[33m"
RED = "\x1b[31m"


@dataclass(frozen=True)
class DisplayContext:
    manual_endpoint: str
    tracker_endpoint: str = "awaiting simulator"
    world: str = "awaiting simulator identity"
    build: str = "awaiting simulator identity"
    profile: str = "awaiting simulator identity"
    run: str = "awaiting simulator identity"
    authority_policy: str = "AUTOMATIC"


def _finite(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _number(value: Any, *, width: int = 0, precision: int = 2,
            sign: bool = False, missing: str = "--") -> str:
    number = _finite(value)
    if number is None:
        return missing.rjust(width) if width else missing
    spec = f"{'+' if sign else ''}{width}.{precision}f" if width else (
        f"{'+' if sign else ''}.{precision}f")
    return format(number, spec)


def _pair(value: Any) -> tuple[Any, Any]:
    if isinstance(value, (list, tuple)) and len(value) == 2:
        return value[0], value[1]
    return None, None


def _mapping_value(mapping: Any, key: int) -> Any:
    if not isinstance(mapping, dict):
        return None
    return mapping.get(str(key), mapping.get(key))


def context_from_status(manual_endpoint: str, status: dict[str, Any]) -> DisplayContext:
    identity = status.get("identity") if isinstance(status.get("identity"), dict) else {}
    endpoints = status.get("endpoints") if isinstance(status.get("endpoints"), dict) else {}
    profile = str(identity.get("profile", "awaiting simulator identity"))
    policy = status.get("authority_policy")
    if not isinstance(policy, str):
        policy = "AUTOMATIC"  # the tower reports its configured policy in every status
    return DisplayContext(
        manual_endpoint=str(endpoints.get("manual", manual_endpoint)),
        tracker_endpoint=str(endpoints.get("tracker", "awaiting simulator")),
        world=str(identity.get("world", "awaiting simulator identity")),
        build=str(identity.get("build", "awaiting simulator identity")),
        profile=profile,
        run=str(identity.get("run", "awaiting simulator identity")),
        authority_policy=policy.upper(),
    )


def short_identity(context: DisplayContext) -> tuple[str, str]:
    """World file name and a shortened results path for the information region."""
    # Accept Windows separators too; the display always shows forward slashes.
    world = context.world.replace("\\", "/").rsplit("/", 1)[-1]
    run_parts = context.run.replace("\\", "/").rstrip("/").split("/")
    run = context.run if len(context.run) <= 36 else "…/" + "/".join(run_parts[-2:])
    return world, run


def static_information(context: DisplayContext) -> list[str]:
    """The stationary operator reference. Kept independently testable."""
    world, run = short_identity(context)
    authority = (
        "AUTO authority: tracker-window Space/acquire -> TRACKER; clear/loss -> MANUAL"
        if context.authority_policy == "AUTOMATIC" else
        "EXPLICIT authority: M selects MANUAL; T selects TRACKER"
    )
    return [
        "EO SENSOR TOWER — OPERATOR CONTROL",
        f"Session: {world} | Build: {context.build}",
        f"Profile: {context.profile} | Results: {run}",
        f"Endpoints: OP1 {context.manual_endpoint} | tracker {context.tracker_endpoint}",
        authority,
        "Aim: arrows/IJKL nudge (Manual) or move image offset (Tracker); Shift = large",
        "Vehicle: WASD; Shift fast; X stop | Optics: 1/2/3 view; +/- zoom; R reset",
        "Stop: Space/Esc/5 | Centre: C | Quit: Q | Overrides: M/T | Help: H",
    ]


def compact_information(context: DisplayContext) -> list[str]:
    """The information region for a 14-23 row terminal."""
    full = static_information(context)
    return [
        full[0], full[1], full[3], full[4],
        "Keys: arrows/IJKL aim; WASD vehicle; +/- zoom; Space/Q stop; M/T override",
    ]


def dynamic_status(status: dict[str, Any], *, connected: bool,
                   zoom_camera: int, latest_notice: str,
                   latest_warning: str,
                   acquire_hint: str = "acquire target in tracker window",
                   extra_rows: Sequence[str] = ()) -> list[str]:
    """Render every requested live field without terminal control sequences.

    `extra_rows` are a client's own status lines; they sit after TRAFFIC so
    the notice and alert rows stay last and the plain-text row indices hold.
    """
    mode = str(status.get("mode", "?")).upper()
    sim = _number(status.get("sim_time_s"), width=9, precision=3)
    manual_age = _number(status.get("manual_age_s"), precision=2)
    active_camera = status.get("active_camera_id", status.get("camera_id"))
    active = "?" if active_camera is None else str(active_camera)
    try:
        camera_for_fov = int(active_camera)
    except (TypeError, ValueError):
        camera_for_fov = zoom_camera
    if camera_for_fov not in (1, 2, 3):
        camera_for_fov = zoom_camera
    actual_fov = _mapping_value(status.get("actual_fov_deg"), camera_for_fov)
    requested_fov = _mapping_value(status.get("requested_fov_deg"), camera_for_fov)

    target_pan, target_tilt = _pair(status.get("target_deg"))
    cmd_pan, cmd_tilt = _pair(status.get("commanded_rate_deg_s"))
    wheel_left, wheel_right = _pair(status.get("wheel_rates_rad_s"))
    offset_x, offset_y = _pair(status.get("offset_px"))

    metadata = "NO METADATA"
    if status.get("tracking_valid"):
        metadata = "TARGET VALID / METADATA FRESH"
    elif status.get("camera_id") is not None:
        metadata = "NO TARGET / METADATA " + ("FRESH" if status.get("metadata_fresh") else "STALE")
    tracker_age = status.get("tracker_packet_age_s", status.get("tracker_age_s"))
    if _finite(tracker_age) is not None:
        metadata += f" | packet {_number(tracker_age, precision=2)}s"

    health = status.get("health") if isinstance(status.get("health"), dict) else {}
    streams = health.get("streams_active", "--")
    expected = health.get("streams_expected", "--")
    drops = health.get("queue_drops", "--")
    errors = health.get("consumer_errors", "--")
    depth = health.get("max_queue_depth", "--")
    capacity = health.get("max_queue_capacity", "--")
    malformed = health.get("malformed_inputs", "--")
    frames = health.get("video_frames_sent", "--")
    datagrams = health.get("telemetry_datagrams_sent", "--")
    centering = "ACTIVE" if status.get("centering") else "idle"
    safety = status.get("safety_state", "--")
    policy = str(status.get("authority_policy", "EXPLICIT")).upper()
    reason = str(status.get("authority_reason", "operator selection"))
    if policy == "AUTOMATIC":
        if mode == "TRACKER" and reason == "tracker data expired":
            next_action = "clear target or M for manual control"
        elif mode == "TRACKER":
            next_action = "clear/loss returns Manual"
        elif status.get("auto_tracker_armed"):
            next_action = acquire_hint
        else:
            next_action = "clear + reacquire target to resume"
    else:
        next_action = "M/T selects authority"
    error_x, error_y = _pair(status.get("tracking_error_deg"))
    desired_x, desired_y = _pair(status.get("offset_deg"))
    bound_x, bound_y = _pair(status.get("offset_bounds_px"))
    metadata_age = status.get("metadata_age_s")
    frame_seq = status.get("tracking_frame_seq", "--")
    gyro = status.get("gyro_enabled")
    feedforward = status.get("feedforward_valid")
    gyro_text = "--" if gyro is None else ("ON" if gyro else "OFF")
    ff_text = "--" if feedforward is None else ("READY" if feedforward else "WAIT")
    saturated = status.get("pid_saturated")
    pid = "--" if saturated is None else ("LIMITED" if saturated else "normal")
    # Short class name of the tower's track controller ("module:Class").
    controller = str(status.get("controller") or "PID").rpartition(":")[2]

    return [
        f"LIVE     link {'OK' if connected else 'LOST'} | sim {sim}s | authority {mode} [{policy}]",
        f"AUTH     {reason} | next: {next_action}",
        f"PAN      actual {_number(status.get('pan_deg'), width=8, sign=True)}° | target {_number(target_pan, width=8, sign=True)}° | rate {_number(cmd_pan, width=8, sign=True)}°/s",
        f"TILT     actual {_number(status.get('tilt_deg'), width=8, sign=True)}° | target {_number(target_tilt, width=8, sign=True)}° | rate {_number(cmd_tilt, width=8, sign=True)}°/s",
        f"TRACK    {metadata} | capture {_number(metadata_age, precision=2)}s",
        f"SENSOR   frame {frame_seq} | gyro {gyro_text} | feedforward {ff_text}",
        f"ERROR    x {_number(error_x, sign=True)}° | y {_number(error_y, sign=True)}° | {controller} {pid}",
        f"OFFSET   x {_number(offset_x, sign=True)} / ±{_number(bound_x)} px | y {_number(offset_y, sign=True)} / ±{_number(bound_y)} px | desired {_number(desired_x, sign=True)}°, {_number(desired_y, sign=True)}°",
        f"OPTICS   active camera {active} | zoom keys camera {zoom_camera} | FOV {_number(actual_fov)}° -> {_number(requested_fov)}°",
        f"VEHICLE  wheels L {_number(wheel_left, sign=True)} R {_number(wheel_right, sign=True)} rad/s",
        f"STATE    centre {centering} | safety {safety} | console age {manual_age}s",
        f"HEALTH   workers {streams}/{expected} | queue {depth}/{capacity} | drops {drops} | errors {errors}",
        f"TRAFFIC  video frames {frames} | telemetry {datagrams} | malformed/dropped inputs {malformed}",
        *extra_rows,
        f"NOTICE   {latest_notice or '--'}",
        f"ALERT    {latest_warning or '--'}",
    ]


class TerminalDisplay:
    """Stable TTY display plus a bounded plain-text fallback."""

    def __init__(self, manual_endpoint: str, *, refresh_hz: float,
                 non_tty_interval_s: float, stream: TextIO = sys.stdout,
                 clock: Callable[[], float] = time.monotonic,
                 size_provider: Callable[[], tuple[int, int]] | None = None,
                 is_tty: bool | None = None,
                 title: str = "EO operator console",
                 information: Callable[[DisplayContext], list[str]] = static_information,
                 compact: Callable[[DisplayContext], list[str]] = compact_information,
                 acquire_hint: str = "acquire target in tracker window") -> None:
        if refresh_hz <= 0 or non_tty_interval_s <= 0:
            raise ValueError("display timing must be positive")
        # Another client (the operator station) supplies its own key reference
        # and status rows; the defaults are the manual console's.
        self.title, self.information, self.compact = title, information, compact
        self.acquire_hint = acquire_hint
        self.extra_rows: tuple[str, ...] = ()
        self.manual_endpoint = manual_endpoint
        self.refresh_period_s = 1.0 / refresh_hz
        self.non_tty_interval_s = non_tty_interval_s
        self.stream, self.clock = stream, clock
        self.is_tty = bool(stream.isatty()) if is_tty is None else is_tty
        self.size_provider = size_provider or self._terminal_size
        self.context = DisplayContext(manual_endpoint)
        self.size = (0, 0)
        self.status_row = 1
        self.next_refresh = 0.0
        self.next_plain_heartbeat = 0.0
        self.last_plain_signature: tuple[Any, ...] | None = None
        self.last_notice_key: Any = None
        self.last_health_warning: Any = None
        self.latest_notice = "console started; waiting for simulator feedback"
        self.latest_warning = ""
        self.last_mode: str | None = None
        self.last_connection: bool | None = None
        self.started = False
        self.closed = False

    def _terminal_size(self) -> tuple[int, int]:
        size = shutil.get_terminal_size(fallback=(100, 30))
        return size.columns, size.lines

    def _write(self, text: str) -> None:
        self.stream.write(text)
        self.stream.flush()

    def start(self) -> None:
        if self.started:
            return
        self.started = True
        if self.is_tty:
            self._write(ENTER_SCREEN)
            self._redraw_static()
        else:
            self._write(
                f"{self.title} started | OP1 {self.manual_endpoint} | "
                "simulator identity pending\n")

    def note(self, level: str, message: str) -> None:
        level = level.lower()
        text = f"[{level.upper()}] {message}"
        self.latest_notice = text
        if level in {"warning", "error", "fault"}:
            self.latest_warning = text

    def _ingest(self, status: dict[str, Any], connected: bool) -> None:
        if connected != self.last_connection:
            self.note("info" if connected else "warning",
                      "simulator feedback connected" if connected else "simulator feedback lost")
            self.last_connection = connected
        mode = status.get("mode")
        if isinstance(mode, str) and mode != self.last_mode:
            self.note("info", f"authority changed to {mode.upper()}")
            self.last_mode = mode
        notice = status.get("notice")
        if isinstance(notice, dict):
            key = (notice.get("seq"), notice.get("text"))
            if key != self.last_notice_key and notice.get("text"):
                self.note(str(notice.get("level", "info")), str(notice["text"]))
                self.last_notice_key = key
        elif status.get("message"):
            key = status.get("message")
            if key != self.last_notice_key:
                text = str(key)
                level = "warning" if any(word in text.lower() for word in (
                    "reject", "refus", "stale", "invalid", "error", "fail", "require")) else "info"
                self.note(level, text)
                self.last_notice_key = key
        health = status.get("health")
        if isinstance(health, dict) and health.get("warning"):
            key = ("health", health.get("warning"))
            if key != self.last_health_warning:
                self.note("warning", str(health["warning"]))
                self.last_health_warning = key

    def _redraw_static(self) -> None:
        width, height = self.size_provider()
        self.size = max(20, int(width)), max(8, int(height))
        width, height = self.size
        full = self.information(self.context)
        if height >= 24:
            lines = full
        elif height >= 14:
            lines = self.compact(self.context)
        else:
            lines = [full[0], "Terminal is too small; enlarge it for the full key/status display"]
        # Reserve at least two physical rows for live state and the warning.
        lines = lines[:max(1, height - 3)]
        self._write("\x1b[2J\x1b[H")
        for line in lines:
            self._write(self._fit(line, width) + "\n")
        self._write(self._fit("─" * max(1, width - 1), width) + "\n")
        self.status_row = len(lines) + 2

    @staticmethod
    def _fit(line: str, width: int) -> str:
        usable = max(1, width - 1)
        return line[:usable]

    @staticmethod
    def _style_tty(line: str) -> str:
        """Add restrained label colour after visible-width clipping."""
        if not line:
            return line
        label, separator, rest = line.partition(" ")
        colour = {
            "LIVE": GREEN,
            "AUTH": CYAN,
            "PAN": CYAN,
            "TILT": CYAN,
            "TRACK": GREEN,
            "SENSOR": GREEN,
            "ERROR": YELLOW,
            "OFFSET": CYAN,
            "OPTICS": CYAN,
            "VEHICLE": CYAN,
            "STATE": CYAN,
            "HEALTH": GREEN,
            "TRAFFIC": GREEN,
            "STATION": GREEN,
            "CLIENT": GREEN,
            "NOTICE": CYAN,
            "ALERT": RED if not rest.rstrip().endswith("--") else YELLOW,
        }.get(label.rstrip(), "")
        return f"{BOLD}{colour}{label}{RESET}{separator}{rest}" if colour else line

    def _render_tty(self, status: dict[str, Any], connected: bool,
                    zoom_camera: int) -> None:
        width, height = self.size
        lines = self._dynamic(status, connected, zoom_camera)
        available = max(1, height - self.status_row + 1)
        # Always retain the warning row on a short terminal.
        if len(lines) > available:
            lines = lines[:max(0, available - 1)] + [lines[-1]]
        chunks = []
        for index, line in enumerate(lines):
            fitted = self._fit(line, width)
            chunks.append(
                f"\x1b[{self.status_row + index};1H\x1b[2K{self._style_tty(fitted)}"
            )
        # Clear stale rows after a terminal grew or a future renderer shrinks.
        for index in range(len(lines), available):
            chunks.append(f"\x1b[{self.status_row + index};1H\x1b[2K")
        self._write("".join(chunks))

    @staticmethod
    def _plain_signature(status: dict[str, Any], connected: bool) -> tuple[Any, ...]:
        health = status.get("health") if isinstance(status.get("health"), dict) else {}
        notice = status.get("notice") if isinstance(status.get("notice"), dict) else {}
        return (
            connected, status.get("mode"), status.get("authority_policy"),
            status.get("authority_reason"), status.get("auto_tracker_armed"),
            status.get("camera_id"),
            bool(status.get("tracking_valid")), bool(status.get("metadata_fresh")),
            bool(status.get("centering")), status.get("safety_state"),
            (notice.get("level"), notice.get("text")) if notice else status.get("message"),
            health.get("queue_drops"), health.get("consumer_errors"),
            health.get("malformed_inputs"), health.get("warning"),
        )

    def _render_plain(self, status: dict[str, Any], connected: bool,
                      zoom_camera: int, now: float) -> None:
        signature = self._plain_signature(status, connected)
        changed = signature != self.last_plain_signature
        if not changed and now < self.next_plain_heartbeat:
            return
        lines = self._dynamic(status, connected, zoom_camera)
        # Concise, one physical line. Routine numeric motion is heartbeat-only.
        self._write(" | ".join((lines[0], lines[1], lines[4], lines[11],
                                *self.extra_rows, lines[-1])) + "\n")
        self.last_plain_signature = signature
        self.next_plain_heartbeat = now + self.non_tty_interval_s

    def _dynamic(self, status: dict[str, Any], connected: bool, zoom_camera: int) -> list[str]:
        return dynamic_status(status, connected=connected, zoom_camera=zoom_camera,
                              latest_notice=self.latest_notice,
                              latest_warning=self.latest_warning,
                              acquire_hint=self.acquire_hint, extra_rows=self.extra_rows)

    def update(self, status: dict[str, Any], *, connected: bool,
               zoom_camera: int, force: bool = False,
               extra_rows: Sequence[str] = ()) -> None:
        if not self.started:
            self.start()
        self.extra_rows = tuple(extra_rows)
        self._ingest(status, connected)
        now = self.clock()
        new_context = context_from_status(self.manual_endpoint, status)
        if self.is_tty:
            new_size = self.size_provider()
            layout_changed = new_context != self.context or tuple(new_size) != self.size
            if layout_changed:
                self.context = new_context
                self._redraw_static()
                force = True
            if force or now >= self.next_refresh:
                self._render_tty(status, connected, zoom_camera)
                self.next_refresh = now + self.refresh_period_s
        else:
            self.context = new_context
            self._render_plain(status, connected, zoom_camera, now)

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        if self.started and self.is_tty:
            self._write(LEAVE_SCREEN)
