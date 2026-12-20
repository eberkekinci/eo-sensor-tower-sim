"""Host operating-system differences, kept in one place.

Every Ubuntu/Windows branch in the project lives here so that callers stay
platform-neutral and no script needs a per-OS twin. macOS keeps the existing
best-effort handling. Linux behaviour is the timing-certified reference and must
not change; Windows details marked *unverified* have not yet been checked
against a real Webots installation.

Functions that branch take an optional ``platform`` (a ``sys.platform`` value)
so tests can exercise every branch on any host.
"""
from __future__ import annotations

import atexit
import configparser
import os
from pathlib import Path
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Any, BinaryIO, Callable, Mapping


def _platform(platform: str | None) -> str:
    return sys.platform if platform is None else platform


def is_windows(platform: str | None = None) -> bool:
    return _platform(platform) == "win32"


def is_macos(platform: str | None = None) -> bool:
    return _platform(platform) == "darwin"


# --------------------------------------------------------------------------
# Native bridge library
# --------------------------------------------------------------------------

BRIDGE_BUILD_DIR = Path("build/eo_net_bridge")
_LIBRARY_SUFFIXES = (".so", ".dll", ".dylib")


def bridge_library_filename(platform: str | None = None) -> str:
    """The file CMake produces for the eo_net_bridge shared library."""
    if is_windows(platform):
        return "eo_net_bridge.dll"
    if is_macos(platform):
        return "libeo_net_bridge.dylib"
    return "libeo_net_bridge.so"


def default_bridge_library_path(root: Path | None = None, platform: str | None = None) -> Path:
    """``build/eo_net_bridge/<platform library>``, absolute when ``root`` is given."""
    relative = BRIDGE_BUILD_DIR / bridge_library_filename(platform)
    return relative if root is None else Path(root) / relative


def wrong_platform_library(path: Path, platform: str | None = None) -> str | None:
    """Explain a configured library whose format cannot load on this OS, else None."""
    suffix = Path(path).suffix.lower()
    expected = bridge_library_filename(platform)
    if suffix in _LIBRARY_SUFFIXES and suffix != Path(expected).suffix:
        return (f"{path} is a {suffix} library, which cannot load on this operating system; "
                f"it needs {expected}. Remove the explicit library_path to use the platform default.")
    return None


def build_hint(platform: str | None = None) -> str:
    return f"Run {venv_python_hint(platform)} scripts/build.py."


# --------------------------------------------------------------------------
# Checkout-local virtual environment
# --------------------------------------------------------------------------

def venv_python(root: Path | None = None, platform: str | None = None) -> Path:
    relative = Path(".venv/Scripts/python.exe") if is_windows(platform) else Path(".venv/bin/python")
    return relative if root is None else Path(root) / relative


def venv_python_hint(platform: str | None = None) -> str:
    """The interpreter spelling users type in a hint message on this OS."""
    return ".venv\\Scripts\\python" if is_windows(platform) else ".venv/bin/python"


# --------------------------------------------------------------------------
# Host clock and timer resolution
# --------------------------------------------------------------------------

#: Host monotonic clock in integer nanoseconds for pacing and arrival timing.
#: Linux/macOS: ``time.monotonic_ns`` (unchanged reference behaviour). Windows:
#: ``time.perf_counter_ns`` (QueryPerformanceCounter), because Python 3.12's
#: Windows ``monotonic`` is GetTickCount64 with ~15.6 ms resolution, too coarse
#: for 8 ms steps. Every producer or comparer of pacing timestamps uses this one
#: function so all processes on a host share a clock domain.
monotonic_ns = time.perf_counter_ns if sys.platform == "win32" else time.monotonic_ns

_high_resolution_timer = False


def enable_high_resolution_timer() -> bool:
    """Request 1 ms Windows timer resolution for this process; no-op elsewhere.

    Since Windows 10 2004 ``timeBeginPeriod`` is per process, so every pacing
    process calls this at startup. Returns True when the request is active.
    """
    global _high_resolution_timer
    if sys.platform != "win32":
        return False
    if _high_resolution_timer:
        return True
    import ctypes
    try:
        winmm = ctypes.WinDLL("winmm")
    except OSError:
        return False
    if winmm.timeBeginPeriod(1) != 0:  # TIMERR_NOERROR
        return False
    _high_resolution_timer = True
    atexit.register(winmm.timeEndPeriod, 1)
    return True


# --------------------------------------------------------------------------
# Sockets
# --------------------------------------------------------------------------

_SIO_UDP_CONNRESET = 0x9800000C  # _WSAIOW(IOC_VENDOR, 12)


def ignore_udp_connreset(sock: socket.socket) -> bool:
    """Stop Windows reporting ICMP port-unreachable as a later recv error.

    On Windows, sending to a closed UDP port makes the next ``recvfrom`` on the
    same socket raise ``ConnectionResetError`` (WSAECONNRESET); Linux does not.
    Python's ``socket.ioctl`` does not accept SIO_UDP_CONNRESET, so this calls
    WSAIoctl directly. No-op elsewhere; returns True when the option was set.
    """
    if sys.platform != "win32" or sock.type != socket.SOCK_DGRAM:
        return False
    import ctypes
    from ctypes import wintypes
    ws2 = ctypes.WinDLL("ws2_32")
    ws2.WSAIoctl.argtypes = [ctypes.c_size_t, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD,
                             ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD),
                             ctypes.c_void_p, ctypes.c_void_p]
    ws2.WSAIoctl.restype = ctypes.c_int
    enabled = wintypes.BOOL(False)
    returned = wintypes.DWORD(0)
    result = ws2.WSAIoctl(sock.fileno(), _SIO_UDP_CONNRESET, ctypes.byref(enabled),
                          ctypes.sizeof(enabled), None, 0, ctypes.byref(returned), None, None)
    return result == 0


# --------------------------------------------------------------------------
# Child process groups
# --------------------------------------------------------------------------

def process_group_popen_kwargs(platform: str | None = None) -> dict:
    """Popen arguments that put a child (and its children) in its own group."""
    if is_windows(platform):
        return {"creationflags": getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0x00000200)}
    return {"start_new_session": True}


def request_process_group_stop(process: subprocess.Popen) -> None:
    """Ask a group started with ``process_group_popen_kwargs`` to stop.

    Signal-handler safe and non-blocking. POSIX: SIGTERM to the session group
    (the reference behaviour). Windows: CTRL_BREAK to the console group.
    """
    if process.poll() is not None:
        return
    if sys.platform == "win32":
        try:
            process.send_signal(signal.CTRL_BREAK_EVENT)
        except OSError:
            pass
    else:
        os.killpg(process.pid, signal.SIGTERM)


def force_process_tree_stop(process: subprocess.Popen) -> None:
    """Windows escalation: end the process and all its descendants.

    Only used after a graceful stop request timed out, so controllers launched
    by the simulator are not orphaned. POSIX keeps its reference behaviour and
    never escalates.
    """
    if sys.platform != "win32" or process.poll() is not None:
        return
    subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"],
                   capture_output=True, check=False)


def simulator_output_needs_pipe(platform: str | None = None) -> bool:
    """True where the simulator's console output must be read through a pipe.

    Windows ``webots.exe`` is a launcher for ``webots-bin.exe``. It forwards
    Webots and controller output through a pipe but writes nothing to a file
    handle (checked against an installed R2025a nightly), so the launcher
    copies the pipe into the log. Elsewhere Webots writes the log directly.
    """
    return is_windows(platform)


def copy_pipe_to_file(pipe: BinaryIO, destination: BinaryIO) -> threading.Thread:
    """Copy binary ``pipe`` into open binary ``destination`` on a daemon thread.

    Each chunk is written and flushed as it arrives so the log stays live, and
    the pipe is always drained so the simulator never blocks on its output.
    The thread ends at end of file, or quietly if ``destination`` was closed
    first because a straggling process held the pipe open.
    """
    def copy() -> None:
        try:
            while chunk := pipe.read1(65536):
                destination.write(chunk)
                destination.flush()
        except (OSError, ValueError):
            pass
        finally:
            pipe.close()

    thread = threading.Thread(target=copy, name="simulator-output-copy", daemon=True)
    thread.start()
    return thread


# --------------------------------------------------------------------------
# Webots installation
# --------------------------------------------------------------------------

#: Windows Webots ships inside an MSYS2 tree. Current R2025a nightlies use the
#: UCRT64 environment (checked against an installed nightly); older builds used
#: MINGW64. Either is accepted, UCRT64 first.
_WINDOWS_WEBOTS_BIN_DIRS = ("msys64/ucrt64/bin", "msys64/mingw64/bin")


def webots_executable(home: Path, platform: str | None = None) -> Path:
    """The Webots launcher under ``home``.

    On Windows this is the first MSYS2 environment folder that holds
    ``webots.exe``, or the current UCRT64 location when none does.
    """
    if is_windows(platform):
        candidates = [Path(home) / folder / "webots.exe" for folder in _WINDOWS_WEBOTS_BIN_DIRS]
        return next((path for path in candidates if path.is_file()), candidates[0])
    return Path(home) / "webots"


def is_webots_command(command: object) -> bool:
    """True for a recorded launch command naming the system Webots executable.

    Accepts the bare ``webots`` of older runs, a POSIX path, or a Windows
    ``...\\webots.exe`` path, whichever OS recorded it.
    """
    from pathlib import PureWindowsPath
    return isinstance(command, str) and PureWindowsPath(command).stem.lower() == "webots"


def webots_fingerprint_files(home: Path, platform: str | None = None) -> tuple[Path, ...]:
    """Installed binaries whose digests detect a changed installation.

    Like ``webots`` + ``bin/webots-bin`` on Linux, the Windows ``webots.exe``
    is a small launcher for ``webots-bin.exe`` beside it, so both are recorded.
    """
    if is_windows(platform):
        launcher = webots_executable(home, platform)
        return (launcher, launcher.with_name("webots-bin.exe"))
    return (Path(home) / "webots", Path(home) / "bin/webots-bin")


def default_webots_homes(platform: str | None = None,
                         environ: Mapping[str, str] | None = None) -> list[Path]:
    """Candidate installation folders, most specific first."""
    environ = os.environ if environ is None else environ
    candidates = [Path(environ["WEBOTS_HOME"])] if environ.get("WEBOTS_HOME") else []
    if is_windows(platform):
        for variable, suffix in (("ProgramFiles", "Webots"), ("LOCALAPPDATA", "Programs/Webots")):
            if environ.get(variable):
                candidates.append(Path(environ[variable]) / suffix)
    elif not is_macos(platform):
        candidates.append(Path("/usr/local/webots"))
    return candidates


def webots_cache_dir(platform: str | None = None,
                     environ: Mapping[str, str] | None = None) -> Path:
    """Webots' downloaded-asset cache (Qt CacheLocation + ``/assets``)."""
    environ = os.environ if environ is None else environ
    if is_windows(platform):
        base = Path(environ.get("LOCALAPPDATA") or Path.home() / "AppData/Local")
        return base / "Cyberbotics/Webots/cache/assets"
    if is_macos(platform):
        return Path.home() / "Library/Caches/Cyberbotics/Webots/assets"
    return Path.home() / ".cache/Cyberbotics/Webots/assets"


def _windows_registry_value(path: str, name: str) -> str | None:
    try:
        import winreg
    except ImportError:
        return None
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, path) as key:
            value, _kind = winreg.QueryValueEx(key, name)
    except OSError:
        return None
    return value if isinstance(value, str) else None


def webots_python_command(release: str, platform: str | None = None,
                          environ: Mapping[str, str] | None = None) -> tuple[str, list[str]]:
    """Webots' Preferences > General > Python command, as (text, argv).

    Webots keeps its preferences per release (`Webots-<release>`).
    """
    environ = os.environ if environ is None else environ
    if is_windows(platform):
        # Qt stores the same preference in the registry on Windows (unverified).
        key = rf"Software\Cyberbotics\Webots-{release}"
        command = (_windows_registry_value(key + r"\General", "pythonCommand")
                   or _windows_registry_value(key, "pythonCommand") or "python")
        # One program path that may contain spaces; never POSIX-split it.
        return command, [command.strip().strip('"')] if command.strip() else []
    settings = (Path(environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config")))
                / f"Cyberbotics/Webots-{release}.conf")
    config = configparser.ConfigParser(interpolation=None)
    config.read(settings, encoding="utf-8")
    command = config.get("%General", "pythonCommand", fallback="python3")
    return command, shlex.split(command)


def requires_display_environment(platform: str | None = None) -> bool:
    """True where a GUI needs DISPLAY/WAYLAND_DISPLAY (X11/Wayland desktops)."""
    return not (is_windows(platform) or is_macos(platform))


def enable_ansi_console() -> None:
    """Turn on VT escape processing for this console on Windows; no-op elsewhere."""
    if sys.platform != "win32":
        return
    import ctypes
    kernel32 = ctypes.WinDLL("kernel32")
    handle = kernel32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
    mode = ctypes.c_uint32()
    if kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
        kernel32.SetConsoleMode(handle, mode.value | 0x0004)  # ENABLE_VIRTUAL_TERMINAL_PROCESSING


def is_console_handle(handle: int) -> bool:
    """Whether a Win32 handle is a console. GetConsoleMode fails for NUL, pipes and files."""
    import ctypes
    from ctypes import wintypes
    mode = wintypes.DWORD()
    return bool(ctypes.WinDLL("kernel32").GetConsoleMode(wintypes.HANDLE(handle), ctypes.byref(mode)))


def _stream_is_console(stream: Any) -> bool:
    import msvcrt
    return is_console_handle(msvcrt.get_osfhandle(stream.fileno()))


def stdin_is_interactive(stream: Any = None, platform: str | None = None,
                         is_console: Callable[[Any], bool] | None = None) -> bool:
    """Whether ``stream`` (default ``sys.stdin``) is a terminal a person types into.

    ``isatty()`` alone is not enough on Windows, where it is also true for the
    NUL device (any character device), which is what a process started with
    ``stdin=DEVNULL`` or ``< NUL`` gets. There the handle must also be a
    console. ``is_console`` replaces that Windows check in tests.
    """
    stream = sys.stdin if stream is None else stream
    try:
        if stream is None or not stream.isatty():
            return False
        if not is_windows(platform):
            return True
        return bool((is_console or _stream_is_console)(stream))
    except (AttributeError, ValueError, OSError, ImportError):
        return False


# --------------------------------------------------------------------------
# SUMO (moving_cars traffic)
# --------------------------------------------------------------------------

def find_sumo_tools(platform: str | None = None,
                    environ: Mapping[str, str] | None = None) -> tuple[Path, Path] | None:
    """Locate ``sumo`` and ``netconvert`` on PATH, then under the user's SUMO_HOME."""
    environ = os.environ if environ is None else environ
    sumo, netconvert = shutil.which("sumo"), shutil.which("netconvert")
    if (sumo is None or netconvert is None) and environ.get("SUMO_HOME"):
        suffix = ".exe" if is_windows(platform) else ""
        bin_dir = Path(environ["SUMO_HOME"]) / "bin"
        if (bin_dir / f"sumo{suffix}").is_file() and (bin_dir / f"netconvert{suffix}").is_file():
            sumo, netconvert = str(bin_dir / f"sumo{suffix}"), str(bin_dir / f"netconvert{suffix}")
    if sumo is None or netconvert is None:
        return None
    return Path(sumo), Path(netconvert)


def sumo_home_for(binary: Path, platform: str | None = None) -> Path | None:
    """SUMO_HOME for a resolved ``sumo`` binary: apt layout first, then installer layout."""
    name = "sumo.exe" if is_windows(platform) else "sumo"
    for candidate in (binary.parents[1] / "share/sumo", binary.parents[1]):
        if (candidate / "bin" / name).is_file() and (candidate / "tools/traci").is_dir():
            return candidate
    return None


def sumo_install_hint(platform: str | None = None) -> str:
    if is_windows(platform):
        return "install SUMO with the official Windows installer (it sets SUMO_HOME)"
    return "on Ubuntu run sudo apt install sumo sumo-tools"


# --------------------------------------------------------------------------
# Native build tools
# --------------------------------------------------------------------------

def find_msvc(environ: Mapping[str, str] | None = None) -> Path | None:
    """Installation folder of a Visual Studio with the x64 C++ toolset, via vswhere."""
    environ = os.environ if environ is None else environ
    base = environ.get("ProgramFiles(x86)") or environ.get("ProgramFiles")
    if not base:
        return None
    vswhere = Path(base) / "Microsoft Visual Studio/Installer/vswhere.exe"
    if not vswhere.is_file():
        return None
    result = subprocess.run(
        [str(vswhere), "-latest", "-products", "*", "-requires",
         "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath"],
        capture_output=True, text=True, check=False)
    location = result.stdout.strip().splitlines()
    return Path(location[0]) if result.returncode == 0 and location else None


def build_tools_install_hint(platform: str | None = None) -> str:
    if is_windows(platform):
        return ("install CMake (winget install Kitware.CMake) and Visual Studio 2022 or newer "
                "(Build Tools or an IDE edition) with the 'Desktop development with C++' workload")
    if is_macos(platform):
        return "install CMake and the Xcode command line tools"
    return "on Ubuntu install cmake g++ make"
