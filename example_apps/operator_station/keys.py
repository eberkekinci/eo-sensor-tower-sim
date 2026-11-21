"""Station key map: the manual console's keys, plus tracker keys on keys it leaves free.

Every key the manual console binds keeps its meaning and is handled by
`manual_control.app.Console` itself, so the two maps cannot drift apart. Only
the keys below belong to the station. 1/2 are rebound because here they select
the camera that is viewed, tracked and zoomed, not just the zoom target.
"""
from __future__ import annotations

from dataclasses import dataclass

from manual_control.terminal_keys import Key

# Console keys that request all-stop; the station also clears its track on them.
STOP_KEYS = frozenset({" ", "ESC", "q"})


@dataclass(frozen=True)
class StationAction:
    kind: str       # camera | zoom | acquire | clear | box | algorithm | gyro
    value: int = 0


_ACTIONS = {
    "1": StationAction("camera", 1),
    "2": StationAction("camera", 2),
    "3": StationAction("camera", 3),
    "+": StationAction("zoom", +1), "=": StationAction("zoom", +1),
    "-": StationAction("zoom", -1), "_": StationAction("zoom", -1),
    # Enter is CR on Windows consoles and NL from a POSIX tty with ICRNL.
    "\r": StationAction("acquire"), "\n": StationAction("acquire"),
    # Backspace is DEL on most POSIX terminals and BS on Windows (and Ctrl+H).
    "\x7f": StationAction("clear"), "\b": StationAction("clear"),
    "[": StationAction("box", -1), "]": StationAction("box", +1),
    "\t": StationAction("algorithm"),
    "g": StationAction("gyro"),
}

_LABELS = {" ": "Space", "\r": "Enter", "\n": "Enter", "\x7f": "Backspace",
           "\b": "Backspace", "\t": "Tab", "ESC": "Esc"}

# cv2.waitKey codes the video window accepts. Commands belong to the terminal;
# the window takes only the safety keys, so a STOP pressed while looking at the
# video is never lost to focus.
_WINDOW_KEYS = {32: Key(" "), 27: Key("ESC"), ord("q"): Key("q"), ord("Q"): Key("q", shift=True)}


def station_action(key: Key) -> StationAction | None:
    """The station's own binding for `key`, or None to hand it to the manual console."""
    return _ACTIONS.get(key.name)


def window_key(code: int) -> Key | None:
    """Translate one `cv2.waitKey(...) & 0xFF` code; every non-safety key is ignored."""
    return _WINDOW_KEYS.get(code)


def key_label(key: Key) -> str:
    name = _LABELS.get(key.name, key.name.upper() if len(key.name) == 1 else key.name)
    return ("Ctrl+" if key.ctrl else "") + ("Shift+" if key.shift else "") + name
