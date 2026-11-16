"""Terminal key decoding shared by the discrete operator console."""
from __future__ import annotations
import os
import sys
import time
from dataclasses import dataclass

ESCAPE_SEQUENCE_TIMEOUT_S = 0.02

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


class KeyReader:
    """Single-keypress reader for Windows and POSIX terminals.

    Returns a `Key`, or None when nothing was pressed before the timeout. The
    timeout lets the caller service heartbeat and feedback while there is no
    new keypress. It does not infer whether any key remains held.

    On POSIX, modified arrows arrive as CSI sequences carrying a modifier
    parameter (`ESC [ 1 ; 2 A` is Shift+Up), which is how Shift and Ctrl are
    detected for keys that have no upper-case form. Windows `msvcrt` does not
    report modifiers on arrows at all, so on Windows the Shift tier is reached
    through upper-case I/J/K/L.
    """

    def __init__(self) -> None:
        self.windows = sys.platform == "win32"
        self._restore = None
        self._pending = bytearray()
        self._fd = -1
        if not sys.stdin.isatty():
            raise SystemExit(
                "manual_console needs an interactive terminal (stdin is not a TTY)."
            )
        if not self.windows:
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
        import msvcrt
        deadline = time.monotonic() + timeout_s
        while True:
            if msvcrt.kbhit():
                char = msvcrt.getwch()
                if char in ("\x00", "\xe0"):            # arrow / function prefix
                    name = {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}.get(
                        msvcrt.getwch())
                    return Key(name) if name else None
                if char == "\x1b":                      # Esc: same STOP key as POSIX
                    return Key("ESC")
                return Key.from_char(char)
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
