"""Terminal key decoding shared by the discrete operator console."""
from __future__ import annotations
import os
import sys
import time
from dataclasses import dataclass

from eo_runtime.host import is_console_handle

ESCAPE_SEQUENCE_TIMEOUT_S = 0.02
NOT_INTERACTIVE = "This console needs an interactive terminal (stdin is not a TTY)."

@dataclass(frozen=True)
class Key:
    """One keypress: a normalised name plus the modifiers that came with it.

    Letters are normalised to lower case with `shift` carrying the case, so a
    binding table needs one entry per key rather than one per case.
    """

    name: str
    shift: bool = False
    ctrl: bool = False

    @staticmethod
    def from_char(char: str) -> "Key":
        # Turkish keyboards produce dotless ı / dotted İ at the I position.
        # str.lower(İ) yields two code points (i + combining dot), so explicit
        # aliases are needed even after the terminal correctly decodes UTF-8.
        name = "i" if char in ("ı", "İ") else char.lower()
        return Key(name, shift=char.isupper())


# Win32 console key events. msvcrt.getwch() gives Shift+Arrow the same code as
# a plain arrow, so the console reads key events itself to see modifiers.
_VK_ARROWS = {0x25: "LEFT", 0x26: "UP", 0x27: "RIGHT", 0x28: "DOWN"}
_VK_ESCAPE = 0x1B
_SHIFT_PRESSED = 0x0010
_CTRL_PRESSED = 0x0004 | 0x0008          # RIGHT_CTRL_PRESSED | LEFT_CTRL_PRESSED
_KEY_EVENT = 0x0001


def key_from_console_event(key_down: bool, virtual_key: int, char: str,
                           control_state: int) -> Key | None:
    """Translate one Win32 console KEY_EVENT_RECORD into a `Key`.

    Key releases, bare modifier keys and unbound function keys give None.
    Arrows take Shift/Ctrl from the control-key state captured with the event;
    printable keys keep the existing case-based Shift.
    """
    if not key_down:
        return None
    if virtual_key in _VK_ARROWS:
        return Key(_VK_ARROWS[virtual_key], shift=bool(control_state & _SHIFT_PRESSED),
                   ctrl=bool(control_state & _CTRL_PRESSED))
    if virtual_key == _VK_ESCAPE:
        return Key("ESC")
    if not char or char == "\x00" or "\ud800" <= char <= "\udfff":
        return None                      # modifier/function key or surrogate half
    return Key.from_char(char)


class _WindowsConsoleInput:
    """Nonblocking access to the Win32 console input buffer through ctypes."""

    def __init__(self) -> None:
        import ctypes
        from ctypes import wintypes

        class KeyEventRecord(ctypes.Structure):
            _fields_ = [("bKeyDown", wintypes.BOOL), ("wRepeatCount", wintypes.WORD),
                        ("wVirtualKeyCode", wintypes.WORD), ("wVirtualScanCode", wintypes.WORD),
                        ("UnicodeChar", wintypes.WCHAR), ("dwControlKeyState", wintypes.DWORD)]

        class EventUnion(ctypes.Union):
            _fields_ = [("KeyEvent", KeyEventRecord), ("_size", ctypes.c_byte * 16)]

        class InputRecord(ctypes.Structure):
            _fields_ = [("EventType", wintypes.WORD), ("Event", EventUnion)]

        self._ctypes, self._wintypes, self._record_type = ctypes, wintypes, InputRecord
        self._kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._handle = self._kernel32.GetStdHandle(-10)    # STD_INPUT_HANDLE
        # isatty() is also true for NUL; only a console has an input buffer to read.
        if not is_console_handle(self._handle):
            raise SystemExit(NOT_INTERACTIVE)

    def pending(self) -> int:
        count = self._wintypes.DWORD(0)
        if not self._kernel32.GetNumberOfConsoleInputEvents(self._handle, self._ctypes.byref(count)):
            raise OSError(self._ctypes.get_last_error(), "GetNumberOfConsoleInputEvents failed")
        return count.value

    def read(self) -> tuple[bool, int, str, int, int] | None:
        """One record as (key_down, virtual_key, char, control_state, repeat), or None if not a key."""
        record, read = self._record_type(), self._wintypes.DWORD(0)
        if not self._kernel32.ReadConsoleInputW(self._handle, self._ctypes.byref(record), 1,
                                                self._ctypes.byref(read)):
            raise OSError(self._ctypes.get_last_error(), "ReadConsoleInputW failed")
        if read.value != 1 or record.EventType != _KEY_EVENT:
            return None                  # mouse, focus, resize and menu events
        event = record.Event.KeyEvent
        return (bool(event.bKeyDown), event.wVirtualKeyCode, event.UnicodeChar,
                event.dwControlKeyState, max(1, event.wRepeatCount))


class KeyReader:
    """Single-keypress reader for Windows and POSIX terminals.

    Returns a `Key`, or None when nothing was pressed before the timeout. The
    timeout lets the caller service heartbeat and feedback while there is no
    new keypress. It does not infer whether any key remains held.

    On POSIX, modified arrows arrive as CSI sequences carrying a modifier
    parameter (`ESC [ 1 ; 2 A` is Shift+Up), which is how Shift and Ctrl are
    detected for keys that have no upper-case form. On Windows the reader takes
    key events from the console input buffer, whose control-key state carries
    Shift and Ctrl for arrows (`msvcrt` drops them).
    """

    def __init__(self, windows_console=None) -> None:
        self.windows = sys.platform == "win32"
        self._restore = None
        self._pending = bytearray()
        self._repeats: list[Key] = []
        self._fd = -1
        if not sys.stdin.isatty():
            raise SystemExit(NOT_INTERACTIVE)
        if self.windows:
            self._console = windows_console or _WindowsConsoleInput()
        else:
            import termios
            import tty
            self._termios, self._tty = termios, tty
            self._fd = sys.stdin.fileno()

    def __enter__(self) -> "KeyReader":
        if not self.windows:
            fd = sys.stdin.fileno()
            self._restore = self._termios.tcgetattr(fd)
            self._tty.setcbreak(fd)
            # Disable XON/XOFF. Without this a stray Ctrl+S freezes the terminal
            # and the console looks hung with the vehicle still under command.
            attributes = self._termios.tcgetattr(fd)
            attributes[0] &= ~self._termios.IXON
            self._termios.tcsetattr(fd, self._termios.TCSANOW, attributes)
        return self

    def __exit__(self, *exc) -> None:
        if not self.windows and self._restore is not None:
            # Always restore the terminal, including on an exception. A console
            # that dies leaving the tty in cbreak mode makes the operator's
            # shell unusable.
            self._termios.tcsetattr(sys.stdin.fileno(), self._termios.TCSADRAIN, self._restore)

    def read(self, timeout_s: float) -> Key | None:
        if self.windows:
            return self._read_windows(timeout_s)
        return self._read_posix(timeout_s)

    def _read_windows(self, timeout_s: float) -> Key | None:
        if self._repeats:                               # rest of a repeat-count record
            return self._repeats.pop()
        deadline = time.monotonic() + timeout_s
        while True:
            while self._console.pending():
                record = self._console.read()
                if record is None:
                    continue
                *event, repeat = record
                key = key_from_console_event(*event)
                if key is not None:
                    self._repeats = [key] * (repeat - 1)
                    return key
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.002)

    def _read_posix(self, timeout_s: float) -> Key | None:
        """Read one key, decoding escape sequences from a raw byte buffer.

        Reads through `os.read` on the file descriptor rather than
        `sys.stdin.read`. This is not a style preference. A text stream reads
        the terminal in CHUNKS, so the three bytes of an arrow key land in
        Python's buffer together and the following `select` -- which only sees
        the file descriptor -- reports no input. The sequence then gets torn
        apart and re-read as separate characters, and the first version of this
        console did exactly that: Left arrived as a bare `D` and turned the
        vehicle right, Right arrived as `C` and centred the gimbal. Arrows never
        worked. Buffering the bytes here makes the parser authoritative over its
        own input.
        """
        if not self._pending and not self._fill(timeout_s):
            return None
        return self._take_key()

    def _fill(self, timeout_s: float) -> bool:
        import select
        ready, _, _ = select.select([self._fd], [], [], max(0.0, timeout_s))
        if not ready:
            return False
        chunk = os.read(self._fd, 1024)
        if not chunk:
            return False
        self._pending.extend(chunk)
        return True

    def _take_key(self) -> Key | None:
        """Consume one key from the pending bytes."""
        if self._pending[0] != 0x1B:
            return self._take_character()
        # An escape may be a bare Esc, Alt+key, or a control sequence. Give the
        # rest of the sequence a moment to arrive so a lone Esc cannot hang.
        if len(self._pending) < 2:
            self._fill(ESCAPE_SEQUENCE_TIMEOUT_S)
        if len(self._pending) < 2:
            del self._pending[0]
            return Key("ESC")
        if self._pending[1] not in b"[O":
            del self._pending[0]
            return self._take_character()   # Alt+key: use the complete character
        for _attempt in range(2):
            for index in range(2, len(self._pending)):
                if 0x40 <= self._pending[index] <= 0x7E:
                    body = self._pending[2:index].decode("latin-1")
                    final = chr(self._pending[index])
                    del self._pending[:index + 1]
                    return self._decode_sequence(body, final)
            self._fill(ESCAPE_SEQUENCE_TIMEOUT_S)
        # Unterminated: drop the escape so a malformed sequence cannot wedge the
        # buffer and make every later key unreadable.
        del self._pending[0]
        return None

    def _take_character(self) -> Key | None:
        """Consume one UTF-8 character, preserving fragmented terminal input."""
        first = self._pending[0]
        if first < 0x80:
            return Key.from_char(chr(self._pending.pop(0)))
        length = (2 if 0xC2 <= first <= 0xDF else
                  3 if 0xE0 <= first <= 0xEF else
                  4 if 0xF0 <= first <= 0xF4 else 0)
        if not length:
            del self._pending[0]  # malformed lead/continuation byte
            return None
        if len(self._pending) < length:
            self._fill(ESCAPE_SEQUENCE_TIMEOUT_S)
        if len(self._pending) < length:
            return None  # keep a split character until its next bytes arrive
        try:
            char = bytes(self._pending[:length]).decode("utf-8")
        except UnicodeDecodeError:
            del self._pending[0]  # preserve following ASCII keys / escape sequences
            return None
        del self._pending[:length]
        return Key.from_char(char)

    @staticmethod
    def _decode_sequence(body: str, final: str) -> Key | None:
        """Turn a CSI/SS3 body plus its final byte into a `Key`.

        The modifier parameter is 1 + a bitmask (Shift 1, Alt 2, Ctrl 4), so
        `ESC [ 1 ; 6 A` is Ctrl+Shift+Up.
        """
        name = {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(final)
        if name is None:
            return None
        parameters = body.split(";")
        modifier = 1
        if len(parameters) >= 2 and parameters[1].isdigit():
            modifier = int(parameters[1])
        bits = max(0, modifier - 1)
        return Key(name, shift=bool(bits & 1), ctrl=bool(bits & 4))
