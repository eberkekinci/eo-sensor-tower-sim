"""Operator-station state: one key map over the OP1 console and the measurement session.

The simulator still decides authority. This object only turns keys into OP1
requests or tracker actions and keeps the evidence of what happened. It needs
no OpenCV, so its behaviour is testable without the optional extra.
"""
from __future__ import annotations

import math
import time
from typing import Any, Callable

from manual_control.status_display import DisplayContext, short_identity
from manual_control.terminal_keys import Key

from .keys import STOP_KEYS, key_label, station_action
from .laser import FrameTree, LaserMark, laser_pixel
from .session import AcquisitionError, MeasurementSession

LRF_FRAME = "lrf_range"

STATION_EVENT_FIELDS = (
    "wall_monotonic_ns", "sim_time_s", "event", "reason", "key", "camera_id",
    "track_state", "authority", "authority_reason", "link", "tracker", "gyro",
    "box_px", "measurements", "lrf_range_m",
)


def acquisition_box(width: int, height: int, size: int) -> tuple[int, int, int, int]:
    """Centred square, as in `tracker.ui` (which needs OpenCV to import)."""
    size = min(size, width, height)
    return ((width - size) // 2, (height - size) // 2, size, size)


def station_information(context: DisplayContext) -> list[str]:
    """The stationary key reference; three rows shorter than the console's for the station rows."""
    world, run = short_identity(context)
    return [
        f"OPERATOR STATION — {world} | Build: {context.build}",
        f"Profile: {context.profile} | Results: {run}",
        "Track: 1/2/3 cam; [ ] box; Enter acquire; Bksp clear; Tab CSRT/KCF; G gyro",
        "Aim: arrows/IJKL nudge (Manual) or offset (Tracker); Shift large; R reset",
        "Vehicle: WASD; X halt | +/- zoom | Stop: Space/Esc/5 | C centre | M/T | Q quit",
    ]


def station_compact(context: DisplayContext) -> list[str]:
    full = station_information(context)
    return [full[0], full[2],
            "Keys: arrows aim; WASD vehicle; +/- zoom; Space/Q stop; M/T override"]


class Station:
    def __init__(self, console: Any, session: MeasurementSession, config: Any, *,
                 algorithm: str, gyro_enabled: bool,
                 record: Callable[[dict[str, object]], None],
                 note: Callable[[str, str], None],
                 lrf: Any = None, lrf_max_range_m: float = math.inf, lrf_stale_s: float = 0.2,
                 geometry: Any = None, geometry_unavailable: str | None = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.console, self.session, self.config = console, session, config
        # `lrf` and `geometry` are telemetry receivers (latest() and diagnostics());
        # None when the stream is disabled in config/network.yaml.
        self.lrf, self.lrf_max_range_m, self.lrf_stale_s = lrf, lrf_max_range_m, lrf_stale_s
        self.geometry = geometry
        # Why geometry is off although enabled (its shared port is bound by another station).
        self.geometry_unavailable = geometry_unavailable
        self._tree: FrameTree | None = None
        self._seen_geometry: int | None = None
        self._seen_laser_warning: str | None = None
        self.laser_warning: str | None = None
        self._clock = clock
        self.selected = config.selected_camera
        self.cameras = {camera.camera_id: camera for camera in config.cameras}
        self.box_sizes = dict.fromkeys(self.cameras, config.acquisition_box_initial_px)
        self.algorithm, self.gyro_enabled = algorithm, gyro_enabled
        self.image: Any = None
        self._record, self._note = record, note
        self.status: dict[str, Any] = {}
        self.connected = False
        self._seen_track = (session.state, session.reason)
        self._seen_mode: str | None = None
        self._seen_reason: str | None = None
        self._seen_connected: bool | None = None
        self._seen_offset: Any = None
        self.link_connected_seen = False
        self.tracker_authority_seen = False
        self.operator_stops = 0
        self.dirty = True
        self._sync_zoom_camera()

    # ---------------------------------------------------------------- evidence
    def event(self, name: str, **values: object) -> None:
        sim_time = self.status.get("sim_time_s")
        row: dict[str, object] = {
            "wall_monotonic_ns": time.monotonic_ns(),
            "sim_time_s": "" if sim_time is None else sim_time,
            "event": name, "camera_id": self.selected,
            "track_state": self.session.state,
            "authority": self.status.get("mode", ""),
            "authority_reason": self.status.get("authority_reason", ""),
            "link": "OK" if self.connected else "LOST",
            "tracker": self.algorithm, "gyro": "ON" if self.gyro_enabled else "OFF",
            "box_px": self.box_sizes[self.selected],
            "measurements": self.session.counters["measurements"],
        }
        reading = self._lrf_values()
        row["lrf_range_m"] = "" if reading is None else reading.range_m
        row.update(values)
        self._record(row)

    def _lrf_values(self) -> Any:
        received = self.lrf.latest() if self.lrf is not None else None
        return None if received is None else received.record.values

    # ------------------------------------------------------------ laser mark
    def frame_tree(self) -> FrameTree | None:
        """The latest published geometry, rebuilt only when its version changes."""
        received = self.geometry.latest() if self.geometry is not None else None
        if received is None:
            return None
        values = received.record.values
        if self._tree is None or self._tree.version != values.version:
            self._tree = FrameTree(values)
        return self._tree

    def laser_mark(self) -> tuple[LaserMark | None, str]:
        """The laser's position in the selected camera, or why it cannot be drawn."""
        if self.lrf is None:
            return None, "LRF stream disabled"
        tree = self.frame_tree()
        if tree is None:
            if self.geometry_unavailable:
                return None, f"laser mark off: {self.geometry_unavailable}"
            return None, "laser mark waiting for geometry"
        # A copied tower's frames carry its prefix (tower_b/cam3, tower_b/pan, ...).
        prefix = getattr(self.config, "frame_prefix", "")
        camera, lrf_frame = prefix + self.cameras[self.selected].name, prefix + LRF_FRAME
        if camera not in tree or lrf_frame not in tree:
            return None, f"geometry has no {camera} or {lrf_frame} frame"
        fov = self.session.fov_rad.get(self.selected)
        if fov is None:
            return None, "laser mark waiting for camera FOV"
        received = self.lrf.latest()
        if received is None:
            return None, "laser mark waiting for range"
        values = received.record.values
        stale = self._clock() - received.received_s > self.lrf_stale_s
        no_return = values.range_m >= self.lrf_max_range_m
        joints = {prefix + name: math.radians(float(self.status.get(f"{name}_deg") or 0.0))
                  for name in ("pan", "tilt")}
        pixel = laser_pixel(tree, camera, lrf_frame, None if no_return else values.range_m, fov,
                            self.config.width_px, self.config.height_px, joints)
        if pixel is None:
            return None, "laser is not in front of this camera"
        state = "stale" if stale else "no_return" if no_return else "hit"
        return LaserMark(pixel[0], pixel[1], state, None if no_return else values.range_m), ""

    def _laser_warning(self, mark: LaserMark | None) -> str | None:
        """Laser outside the tracked box: the range is not the target's."""
        box = self.session.box
        if mark is None or box is None or self.session.state != "TRACKING":
            return None
        x, y, width, height = box
        if x <= mark.u <= x + width and y <= mark.v <= y + height:
            return None
        offset = self.status.get("offset_px")
        if isinstance(offset, (list, tuple)) and any(abs(float(value)) > 1e-9 for value in offset):
            return "offset set: laser off target (R zeroes it)"
        return "laser off target"

    def lrf_row(self) -> str:
        if self.lrf is None:
            return "LRF      stream disabled in config/network.yaml"
        reading, diagnostics = self.lrf.latest(), self.lrf.diagnostics()
        tail = (f"rx {diagnostics['received']} | gaps {diagnostics['sequence_gaps']}"
                f" | bad {diagnostics['malformed']}")
        if diagnostics.get("fatal_error"):
            return f"LRF      receiver failed: {diagnostics['fatal_error']}"
        if reading is None:
            reason = f" (last error {diagnostics['last_error']})" if diagnostics.get("last_error") else ""
            return f"LRF      waiting for range{reason} | {tail}"
        received_s, reading = reading.received_s, reading.record.values
        if reading.range_m >= self.lrf_max_range_m:
            # The lookup table's last entry: nothing inside the beam's range.
            value = f"no return (max {self.lrf_max_range_m:g} m)"
        elif not reading.in_configured_range:
            value = f"{reading.range_m:.2f} m OUT OF RANGE"
        else:
            value = f"{reading.range_m:.2f} m"
        age = self._clock() - received_s
        fresh = "STALE" if age > self.lrf_stale_s else "fresh"
        return f"LRF      range {value} | {fresh} {age:.2f}s | {tail}"

    def rows(self) -> list[str]:
        """Three status rows for the terminal, between TRAFFIC and NOTICE."""
        counters = self.session.counters
        track = self.session.state
        if track == "LOST":
            track += f" {self.session.reason}"
        return [
            self.lrf_row(),
            f"STATION  cam {self.selected} | {self.algorithm.upper()} | box {self.box_sizes[self.selected]}px"
            f" | gyro {'ON' if self.gyro_enabled else 'OFF'} | track {track}",
            f"CLIENT   EOM2 {counters['measurements']} | ff {counters['feedforward_valid']}"
            f" | inval {counters['invalidations']} | drops {counters['send_dropped']} | {self._geometry_text()}",
        ]

    def _geometry_text(self) -> str:
        if self.geometry is None:
            return f"geometry off ({self.geometry_unavailable})" if self.geometry_unavailable \
                else "geometry disabled"
        received, diagnostics = self.geometry.latest(), self.geometry.diagnostics()
        if received is None:
            error = diagnostics.get("last_error")
            return f"geometry waiting{f' ({error})' if error else ''}"
        values = received.record.values
        return f"geometry {values.version:08x} {len(values.frames)} frames"

    # -------------------------------------------------------------- key input
    def handle_key(self, key: Key) -> bool:
        """Apply one keypress; False means exit."""
        self.dirty = True
        action = station_action(key)
        if action is None:
            # Exactly the manual console's behaviour for every key it binds.
            keep_running = self.console.on_key(key)
            if key.name in STOP_KEYS:
                self.operator_stops += 1
                self.session.clear("operator_stop")
            self.event("operator_key", key=key_label(key))
            if self.console.local_notice:
                self._note("info", self.console.local_notice)
                self.console.local_notice = None
            return keep_running
        reason = getattr(self, f"_{action.kind}")(action.value)
        self.event("operator_key", key=key_label(key), reason=reason or "")
        return True

    def acquire(self) -> str:
        """Acquire the centred box on the selected camera's latest frame."""
        if self.image is None:
            self._note("warning", f"no frame from camera {self.selected} yet; cannot acquire")
            return "refused_no_frame"
        try:
            self.session.acquire(self.image, self.acquisition(), self.algorithm)
        except AcquisitionError as error:
            self._note("warning", f"acquisition failed: {error}")
            return f"acquisition_failed: {error}"
        return "acquire"

    def acquisition(self) -> tuple[int, int, int, int]:
        return acquisition_box(self.config.width_px, self.config.height_px,
                               self.box_sizes[self.selected])

    def _sync_zoom_camera(self) -> None:
        if self.cameras[self.selected].fov_commandable:
            self.console.camera = self.selected

    def _carried_text(self) -> str:
        return ", ".join(f"{camera_id} ({camera.name})" for camera_id, camera in self.cameras.items())

    def _camera(self, camera_id: int) -> str:
        if camera_id == self.selected:
            return "unchanged"
        if camera_id not in self.cameras:
            self._note("warning", f"camera {camera_id} is not on this tower; it carries {self._carried_text()}")
            return "refused_absent_camera"
        self.selected, self.image = camera_id, None
        self._sync_zoom_camera()
        self.session.clear("camera_changed")
        return "camera_changed"

    def _zoom(self, direction: int) -> str:
        if not self.cameras[self.selected].fov_commandable:
            zoomable = [str(camera_id) for camera_id, camera in self.cameras.items() if camera.fov_commandable]
            where = f"zoom works on camera{'s' if len(zoomable) > 1 else ''} {' and '.join(zoomable)}" \
                if zoomable else "no camera on this tower can zoom"
            self._note("warning", f"camera {self.selected} has a fixed FOV; {where}")
            return "refused_fixed_fov"
        self.console.send("ZOOM", str(self.selected), "1" if direction > 0 else "-1")
        return "zoom_in" if direction > 0 else "zoom_out"

    def _acquire(self, _value: int) -> str:
        return self.acquire()

    def _clear(self, _value: int) -> str:
        self.session.clear("operator_clear")
        return "operator_clear"

    def _box(self, sign: int) -> str:
        old = self.box_sizes[self.selected]
        new = max(self.config.acquisition_box_min_px,
                  min(self.config.acquisition_box_max_px,
                      old + sign * self.config.acquisition_box_key_step_px))
        if new == old:
            return "box_at_limit"
        self.box_sizes[self.selected] = new
        self.session.clear("box_changed")
        return "box_changed"

    def _algorithm(self, _value: int) -> str:
        self.algorithm = "kcf" if self.algorithm == "csrt" else "csrt"
        self.session.clear("algorithm_changed")
        return "algorithm_changed"

    def _gyro(self, _value: int) -> str:
        self.gyro_enabled = not self.gyro_enabled
        self.session.reset_feedforward()
        return "gyro_on" if self.gyro_enabled else "gyro_off"

    # ------------------------------------------------------- state transitions
    def poll(self, status: dict[str, Any], connected: bool) -> bool:
        """Record track, authority and link transitions; True when the window should redraw."""
        self.status, self.connected = status, connected
        changed = False
        track = (self.session.state, self.session.reason)
        if track != self._seen_track:
            self._seen_track = track
            self.event("track_state", reason=self.session.reason)
            if self.session.state == "LOST":
                self._note("warning", f"track lost: {self.session.reason}")
            changed = True
        if connected != self._seen_connected:
            self._seen_connected = connected
            self.event("link", reason="connected" if connected else
                       "lost" if self.link_connected_seen else "waiting")
            self.link_connected_seen = self.link_connected_seen or connected
            changed = True
        mode, reason = status.get("mode"), status.get("authority_reason")
        if isinstance(mode, str) and mode != self._seen_mode:
            self._seen_mode, self._seen_reason = mode, reason
            self.tracker_authority_seen = self.tracker_authority_seen or mode == "TRACKER"
            self.event("authority", reason=str(reason or ""))
            changed = True
        elif reason != self._seen_reason:
            self._seen_reason = reason
            self.event("authority_reason", reason=str(reason or ""))
        offset = status.get("offset_px")
        if offset != self._seen_offset:
            self._seen_offset = offset
            changed = True
        received = self.geometry.latest() if self.geometry is not None else None
        version = None if received is None else received.record.values.version
        if version != self._seen_geometry:
            self._seen_geometry = version
            self.event("geometry", reason=f"version {version:08x}, {len(received.record.values.frames)} frames")
            changed = True
        self.laser_warning = self._laser_warning(self.laser_mark()[0])
        if self.laser_warning != self._seen_laser_warning:
            self._seen_laser_warning = self.laser_warning
            if self.laser_warning:
                self._note("warning", self.laser_warning)
            self.event("laser_target", reason=self.laser_warning or "on target")
            changed = True
        return changed
