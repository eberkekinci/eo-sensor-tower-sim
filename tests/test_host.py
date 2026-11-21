"""Every host.py branch, exercised on any OS by passing an explicit platform."""
import io
import os
from pathlib import Path, PureWindowsPath
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from eo_runtime import host

ROOT = Path(__file__).resolve().parents[1]


class BridgeLibraryTests(unittest.TestCase):
    def test_each_os_names_its_own_library_format(self):
        self.assertEqual(host.bridge_library_filename("win32"), "eo_net_bridge.dll")
        self.assertEqual(host.bridge_library_filename("linux"), "libeo_net_bridge.so")
        self.assertEqual(host.bridge_library_filename("darwin"), "libeo_net_bridge.dylib")
        self.assertEqual(host.default_bridge_library_path(ROOT, "win32"),
                         ROOT / "build/eo_net_bridge/eo_net_bridge.dll")

    def test_a_foreign_library_format_is_explained(self):
        message = host.wrong_platform_library(Path("build/eo_net_bridge/libeo_net_bridge.so"), "win32")
        self.assertIn("eo_net_bridge.dll", message)
        self.assertIsNone(host.wrong_platform_library(Path("x/eo_net_bridge.dll"), "win32"))
        self.assertIsNone(host.wrong_platform_library(Path("x/custom_bridge"), "win32"))
        self.assertIn("libeo_net_bridge.so", host.wrong_platform_library(Path("x/eo_net_bridge.dll"), "linux"))


class EnvironmentTests(unittest.TestCase):
    def test_venv_interpreter_per_os(self):
        self.assertEqual(host.venv_python(ROOT, "win32"), ROOT / ".venv/Scripts/python.exe")
        self.assertEqual(host.venv_python(ROOT, "linux"), ROOT / ".venv/bin/python")
        self.assertEqual(host.venv_python_hint("win32"), ".venv\\Scripts\\python")
        self.assertIn("scripts/build.py", host.build_hint("linux"))

    def test_display_requirement_only_on_x11_wayland_desktops(self):
        self.assertTrue(host.requires_display_environment("linux"))
        self.assertFalse(host.requires_display_environment("win32"))
        self.assertFalse(host.requires_display_environment("darwin"))


class ClockTests(unittest.TestCase):
    def test_pacing_clock_is_monotonic_ns_on_posix_and_qpc_on_windows(self):
        import time
        expected = time.perf_counter_ns if sys.platform == "win32" else time.monotonic_ns
        self.assertIs(host.monotonic_ns, expected)
        first, second = host.monotonic_ns(), host.monotonic_ns()
        self.assertLessEqual(first, second)

    def test_timer_request_is_a_no_op_off_windows(self):
        if sys.platform == "win32":
            self.assertTrue(host.enable_high_resolution_timer())
            self.assertTrue(host.enable_high_resolution_timer())  # idempotent
        else:
            self.assertFalse(host.enable_high_resolution_timer())


class ConsoleTests(unittest.TestCase):
    class _Stream:
        def __init__(self, tty):
            self.tty = tty

        def isatty(self):
            if self.tty is None:
                raise ValueError("I/O operation on closed file")
            return self.tty

    def test_windows_also_needs_a_console_behind_a_tty(self):
        tty, pipe, closed = self._Stream(True), self._Stream(False), self._Stream(None)
        self.assertTrue(host.stdin_is_interactive(tty, "linux"))
        self.assertTrue(host.stdin_is_interactive(tty, "win32", is_console=lambda stream: True))
        self.assertFalse(host.stdin_is_interactive(tty, "win32", is_console=lambda stream: False))
        for platform in ("linux", "win32"):
            with self.subTest(platform=platform):
                self.assertFalse(host.stdin_is_interactive(pipe, platform, is_console=lambda stream: True))
                self.assertFalse(host.stdin_is_interactive(closed, platform, is_console=lambda stream: True))
        with patch.object(sys, "stdin", None):
            self.assertFalse(host.stdin_is_interactive())

    def test_the_null_device_is_never_interactive(self):
        # On Windows NUL reports isatty() True, so this checks the real console test.
        with open(os.devnull, "rb") as null:
            self.assertFalse(host.stdin_is_interactive(null))


class SocketTests(unittest.TestCase):
    def test_connreset_option_applies_only_to_windows_udp(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp, \
                socket.socket(socket.AF_INET, socket.SOCK_STREAM) as tcp:
            self.assertEqual(host.ignore_udp_connreset(udp), sys.platform == "win32")
            self.assertFalse(host.ignore_udp_connreset(tcp))

    @unittest.skipUnless(sys.platform == "win32", "Windows reports ICMP port-unreachable on recvfrom")
    def test_closed_peer_does_not_break_the_next_receive_on_windows(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as gone:
            gone.bind(("127.0.0.1", 0))
            closed_port = gone.getsockname()[1]
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
            self.assertTrue(host.ignore_udp_connreset(client))
            client.bind(("127.0.0.1", 0))
            client.settimeout(0.2)
            client.sendto(b"ping", ("127.0.0.1", closed_port))
            with self.assertRaises(socket.timeout):  # not ConnectionResetError
                client.recvfrom(16)


class ProcessGroupTests(unittest.TestCase):
    def test_group_flags_per_os(self):
        self.assertEqual(host.process_group_popen_kwargs("linux"), {"start_new_session": True})
        self.assertEqual(host.process_group_popen_kwargs("win32"), {"creationflags": 0x00000200})

    def test_child_group_starts_and_stops(self):
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"],
                                 **host.process_group_popen_kwargs())
        try:
            host.request_process_group_stop(child)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                host.force_process_tree_stop(child)  # Windows escalation path
                child.wait(timeout=10)
        finally:
            if child.poll() is None:
                child.kill()
        self.assertIsNotNone(child.returncode)


class SimulatorOutputTests(unittest.TestCase):
    def test_only_windows_reads_simulator_output_through_a_pipe(self):
        self.assertTrue(host.simulator_output_needs_pipe("win32"))
        self.assertFalse(host.simulator_output_needs_pipe("linux"))
        self.assertFalse(host.simulator_output_needs_pipe("darwin"))

    def test_child_output_is_copied_to_the_log_until_end_of_file(self):
        script = "import sys; sys.stdout.write('first\\n'); sys.stdout.flush(); sys.stderr.write('second\\n')"
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "webots.log"
            with path.open("wb") as log:
                child = subprocess.Popen([sys.executable, "-c", script],
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
                copier = host.copy_pipe_to_file(child.stdout, log)
                child.wait(timeout=30)
                copier.join(timeout=10)
                self.assertFalse(copier.is_alive())
            self.assertTrue(child.stdout.closed)
            self.assertEqual(path.read_bytes().replace(b"\r\n", b"\n"), b"first\nsecond\n")

    def test_closed_log_ends_the_copy_quietly(self):
        class EndlessPipe:
            closed = False
            def read1(self, size):
                return b"x"
            def close(self):
                self.closed = True

        pipe, log = EndlessPipe(), io.BytesIO()
        log.close()
        copier = host.copy_pipe_to_file(pipe, log)
        copier.join(timeout=10)
        self.assertFalse(copier.is_alive())
        self.assertTrue(pipe.closed)


class WebotsLocationTests(unittest.TestCase):
    def test_executable_and_fingerprints_per_os(self):
        home = Path("W")
        # An empty home falls back to the current UCRT64 layout.
        self.assertEqual(host.webots_executable(home, "win32"), home / "msys64/ucrt64/bin/webots.exe")
        self.assertEqual(host.webots_fingerprint_files(home, "win32"),
                         (home / "msys64/ucrt64/bin/webots.exe", home / "msys64/ucrt64/bin/webots-bin.exe"))
        self.assertEqual(host.webots_executable(home, "linux"), home / "webots")
        self.assertEqual(host.webots_fingerprint_files(home, "linux"), (home / "webots", home / "bin/webots-bin"))

    def test_windows_executable_found_in_either_msys2_environment(self):
        for installed, expected in ((["msys64/mingw64/bin"], "msys64/mingw64/bin"),
                                    (["msys64/ucrt64/bin"], "msys64/ucrt64/bin"),
                                    (["msys64/mingw64/bin", "msys64/ucrt64/bin"], "msys64/ucrt64/bin")):
            with self.subTest(installed=installed), tempfile.TemporaryDirectory() as temporary:
                home = Path(temporary)
                for folder in installed:
                    (home / folder).mkdir(parents=True)
                    (home / folder / "webots.exe").touch()
                self.assertEqual(host.webots_executable(home, "win32"), home / expected / "webots.exe")
                self.assertEqual(host.webots_fingerprint_files(home, "win32"),
                                 (home / expected / "webots.exe", home / expected / "webots-bin.exe"))

    def test_default_homes_prefer_webots_home(self):
        environ = {"WEBOTS_HOME": "/opt/w", "ProgramFiles": "C:/Program Files", "LOCALAPPDATA": "C:/L"}
        self.assertEqual(host.default_webots_homes("win32", environ),
                         [Path("/opt/w"), Path("C:/Program Files/Webots"), Path("C:/L/Programs/Webots")])
        self.assertEqual(host.default_webots_homes("linux", {}), [Path("/usr/local/webots")])

    def test_asset_cache_per_os(self):
        self.assertEqual(host.webots_cache_dir("win32", {"LOCALAPPDATA": "C:/L"}),
                         Path("C:/L/Cyberbotics/Webots/cache/assets"))
        self.assertEqual(host.webots_cache_dir("linux", {}), Path.home() / ".cache/Cyberbotics/Webots/assets")

    def test_recorded_commands_from_either_os_are_recognized(self):
        for command in ("webots", "/usr/local/bin/webots", r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe"):
            self.assertTrue(host.is_webots_command(command), command)
        self.assertFalse(host.is_webots_command("webots-bin"))
        self.assertFalse(host.is_webots_command(None))
        self.assertEqual(PureWindowsPath(r"C:\x\webots.exe").stem, "webots")


class SumoTests(unittest.TestCase):
    def test_apt_and_windows_installer_layouts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            apt = root / "usr"
            (apt / "share/sumo/bin").mkdir(parents=True)
            (apt / "share/sumo/bin/sumo").touch()
            (apt / "share/sumo/tools/traci").mkdir(parents=True)
            self.assertEqual(host.sumo_home_for(apt / "bin/sumo", "linux"), apt / "share/sumo")
            installer = root / "Eclipse/Sumo"
            (installer / "bin").mkdir(parents=True)
            (installer / "bin/sumo.exe").touch()
            (installer / "tools/traci").mkdir(parents=True)
            self.assertEqual(host.sumo_home_for(installer / "bin/sumo.exe", "win32"), installer)
            self.assertIsNone(host.sumo_home_for(root / "elsewhere/bin/sumo", "linux"))

    def test_sumo_home_bin_is_a_fallback_when_path_lacks_sumo(self):
        with tempfile.TemporaryDirectory() as directory:
            bin_dir = Path(directory) / "bin"
            bin_dir.mkdir()
            for name in ("sumo.exe", "netconvert.exe"):
                (bin_dir / name).touch()
            with patch.object(host.shutil, "which", return_value=None):
                found = host.find_sumo_tools("win32", {"SUMO_HOME": directory})
                self.assertEqual(found, (bin_dir / "sumo.exe", bin_dir / "netconvert.exe"))
                self.assertIsNone(host.find_sumo_tools("win32", {}))
        self.assertIn("apt install sumo", host.sumo_install_hint("linux"))
        self.assertIn("Windows installer", host.sumo_install_hint("win32"))


class BuildToolTests(unittest.TestCase):
    def test_msvc_lookup_reads_vswhere(self):
        with tempfile.TemporaryDirectory() as directory:
            vswhere = Path(directory) / "Microsoft Visual Studio/Installer/vswhere.exe"
            environ = {"ProgramFiles(x86)": directory}
            self.assertIsNone(host.find_msvc(environ))
            vswhere.parent.mkdir(parents=True)
            vswhere.touch()
            answer = subprocess.CompletedProcess([], 0, "C:\\VS\\2022\\BuildTools\n", "")
            with patch.object(host.subprocess, "run", return_value=answer):
                self.assertEqual(host.find_msvc(environ), Path("C:\\VS\\2022\\BuildTools"))
            with patch.object(host.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "", "")):
                self.assertIsNone(host.find_msvc(environ))
        self.assertIn("Visual Studio", host.build_tools_install_hint("win32"))
        self.assertIn("cmake g++ make", host.build_tools_install_hint("linux"))


if __name__ == "__main__":
    unittest.main()
