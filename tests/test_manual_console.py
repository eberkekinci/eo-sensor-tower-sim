"""Discrete requests, real safety integration, and actual terminal/socket paths."""
from __future__ import annotations
import json
import io
import math
import os
import socket
import sys
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_acquisition.config_loader import load_acquisition_config
from eo_acquisition.diagnostics import DiagnosticLog
from eo_gimbal_control.config import load_control_config
from eo_gimbal_control.commands import CenterCommand, FovCommand, MovementCommand, StopCommand
from eo_gimbal_control.safety import GimbalCommandController
from eo_operator.config import load_operator_config
from eo_operator.control import OperatorControl
from eo_operator.protocol import (
    OperatorRequest, decode, decode_status, encode, encode_status, load_operator_codec,
)
from eo_operator.source import OperatorSource
import manual_control.app as mc
import manual_control.terminal_keys as terminal_keys
from manual_control.status_display import (
    DisplayContext, TerminalDisplay, context_from_status, dynamic_status, static_information,
)

def build():
    acquisition = load_acquisition_config(ROOT)
    control = load_control_config(ROOT, acquisition)
    safety = GimbalCommandController(control, acquisition, DiagnosticLog("test", echo=False))
    return OperatorControl(replace(load_operator_config(ROOT), continuous_pan=False), safety, acquisition, control)  # frozen bounded M1 policy

def request(seq, verb, *args):
    return decode(encode(OperatorRequest(seq, verb, args)))

class ControlTest(unittest.TestCase):
    def setUp(self):
        self.op = build()
        self.now = 0.0
        self.position = [0.0, 0.0]

    def tick(self, manual=(), tracker=(), integrate=False):
        self.now = round(self.now + .008, 9)
        wheels = self.op.step(self.now, tuple(self.position), list(manual), list(tracker))
        output = self.op.safety.update(self.now, *self.position)
        if integrate:
            self.position[0] += output.pan_rate_rad_s * .008
            self.position[1] += output.tilt_rate_rad_s * .008
        return wheels, output

    def test_nudge_reaches_small_angle_and_finishes(self):
        self.tick([request(1, "NUDGE", "pan", "1", "fine")], integrate=True)
        for seq in range(2, 127):
            self.tick([request(seq, "PING")], integrate=True)
        self.assertLess(abs(math.degrees(self.position[0]) - .15), .015)
        self.assertIsNone(self.op.target)
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))

    def test_repeat_flood_bounds_pending_travel(self):
        self.tick([request(i, "NUDGE", "pan", "1", "fast") for i in range(100)])
        self.assertAlmostEqual(math.degrees(self.op.target[0]), self.op.config.max_pending_deg)

    def test_nudge_clamps_target_to_joint_limit(self):
        self.position[0] = math.pi - .001
        self.tick([request(1, "NUDGE", "pan", "1", "fast")])
        self.assertEqual(self.op.target[0], math.pi)

    def test_pulse_expires_even_with_heartbeat(self):
        self.tick([request(1, "DRIVE", "throttle", "1", "fine")])
        peak = 0.
        for seq in range(2, 80):
            wheels, _ = self.tick([request(seq, "PING")])
            peak = max(peak, wheels[0])
        self.assertGreater(peak, 0.)
        self.assertEqual(wheels, (0., 0.))

    def test_pulse_flood_does_not_queue_durations(self):
        self.tick([request(i, "DRIVE", "throttle", "1", "fast") for i in range(100)])
        self.assertAlmostEqual(self.op.drive['throttle'][1], self.now + self.op.config.wheel_pulse_s)
        for _ in range(100):
            wheels, _ = self.tick()
        self.assertEqual(wheels, (0., 0.))

    def test_turn_left_commands_right_wheels_faster(self):
        self.tick()
        wheels, _ = self.tick([request(1, "DRIVE", "turn", "1", "fine")])
        self.assertGreater(wheels[1], wheels[0])

    def test_zoom_retargets_from_requested_endpoint_during_slew(self):
        self.tick([request(1, "ZOOM", "1", "1")])
        first = self.op.safety.take_pending_fov_selections()
        self.assertEqual(len(first), 1)
        self.assertAlmostEqual(math.degrees(first[0].fov_rad), 60.0)
        self.tick([request(2, "ZOOM", "1", "-1")])
        second = self.op.safety.take_pending_fov_selections()
        self.assertEqual(len(second), 1)
        self.assertAlmostEqual(math.degrees(second[0].fov_rad), 70.0)
        self.assertAlmostEqual(math.degrees(self.op.fov_targets_rad[1]), 70.0)

    def fov_selections(self):
        return [round(math.degrees(s.fov_rad), 6) for s in self.op.safety.take_pending_fov_selections()]

    def test_op1_zoom_steps_camera_three_through_its_presets(self):
        # request() runs the OP1 grammar, which once accepted only cameras 1 and 2.
        self.tick([request(1, "ZOOM", "3", "1")])
        self.assertEqual(self.fov_selections(), [6.0])
        self.tick([request(2, "ZOOM", "3", "-1")])
        self.tick([request(3, "ZOOM", "3", "-1")])
        self.assertEqual(self.fov_selections(), [8.0, 10.0])

    def test_mode_change_discards_tracker_batch_then_accepts_new_packet(self):
        self.tick([request(1, "MODE", "TRACKER")], [FovCommand(.008, 1, 1, math.radians(60))])
        self.assertEqual(self.fov_selections(), [])
        self.tick(tracker=[FovCommand(.016, 2, 1, math.radians(60))])
        self.assertEqual(self.fov_selections(), [60.0])

    def test_tracker_cannot_override_manual(self):
        self.tick(tracker=[FovCommand(.008, 500, 1, math.radians(60))])
        self.assertEqual(self.fov_selections(), [])
        self.assertEqual(self.op.stats['tracker_ignored_manual'], 1)

    def test_independent_sequences_and_tracker_replay(self):
        self.tick([request(99999, "MODE", "TRACKER")])
        self.tick(tracker=[FovCommand(.016, 2, 1, math.radians(60))])
        self.tick(tracker=[FovCommand(.024, 2, 1, math.radians(80))])
        self.assertEqual(self.fov_selections(), [60.0])
        self.assertEqual(self.op.stats['rejected'], 1)

    def test_invalid_tracker_packet_does_not_consume_sequence(self):
        self.tick([request(1, "MODE", "TRACKER")])
        self.tick(tracker=[FovCommand(.016, 5, 1, float('nan'))])
        self.tick(tracker=[FovCommand(.024, 5, 1, math.radians(60))])
        self.assertEqual(self.fov_selections(), [60.0])

    def test_tracker_motion_commands_are_always_refused(self):
        # Trackers never drive the tower: MOVE, CENTER and STOP are refused even
        # with Tracker authority, and they do not consume tracker sequence space.
        self.tick([request(1, "MODE", "TRACKER")])
        self.tick(tracker=[MovementCommand(.016, 1, .1, 0.), CenterCommand(.016, 2),
                           StopCommand(.016, 3)])
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))
        self.assertEqual(self.op.stats['rejected'], 3)
        self.assertEqual(self.op.stats['tracker_applied'], 0)
        self.assertIsNone(self.op.last_tracker_seq)
        self.assertFalse(self.op.safety._centering)
        self.assertIn("not accepted from trackers", self.op.message)

    def test_stale_manual_request_does_not_refresh_lease(self):
        self.tick([request(9, "PING")])
        stamp = self.op.manual_received_s
        self.tick([request(8, "NUDGE", "pan", "1", "fast")])
        self.assertEqual(self.op.manual_received_s, stamp)
        self.assertIsNone(self.op.target)

    def test_stop_wins_over_same_batch_motion(self):
        self.tick([request(1, "STOP"), request(2, "MODE", "TRACKER"),
                   request(3, "DRIVE", "throttle", "1", "fast")],
                  [FovCommand(.008, 1, 1, math.radians(60))])
        self.assertEqual(self.op.mode, "MANUAL")
        self.assertEqual(self.op.wheel_rates, [0., 0.])
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))
        self.assertEqual(self.fov_selections(), [])

    def test_disconnect_cancels_manual_target_and_decays(self):
        self.tick([request(1, "NUDGE", "pan", "1", "fast")])
        for _ in range(150):
            self.tick()
        self.assertIsNone(self.op.target)
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))

    def test_tracker_does_not_depend_on_console_heartbeat(self):
        self.tick([request(1, "MODE", "TRACKER")])
        for seq in range(2, 100):
            fov = math.radians(60 if seq % 2 else 80)
            self.tick(tracker=[FovCommand(round(self.now + .008, 9), seq, 1, fov)])
        # The console lease expired long ago; tracker authority and input remain.
        self.assertGreater(self.now, self.op.config.command_timeout_s)
        self.assertEqual(self.op.mode, "TRACKER")
        self.assertEqual(self.op.stats['tracker_applied'], 98)

    def test_center_not_cancelled_by_ping_but_disconnect_stops_it(self):
        self.position[:] = [.5, .2]
        self.tick([request(1, "CENTER")])
        self.tick([request(2, "PING")])
        self.assertNotEqual(self.op.safety.commanded_rates, (0., 0.))
        for _ in range(50):
            self.tick()
        self.assertEqual(self.op.safety.commanded_rates, (0., 0.))

    def test_status_notice_is_backward_compatible_and_marks_rejection(self):
        self.tick([request(1, "MODE", "TRACKER")])
        self.tick([request(2, "CENTER")])
        state = self.op.status(self.now, tuple(self.position))
        self.assertEqual(state["message"], "centre requires Manual mode")
        self.assertEqual(state["notice"]["level"], "warning")
        self.assertGreater(state["notice"]["seq"], 0)

class ProtocolTest(unittest.TestCase):
    def test_status_round_trip_and_configured_codec(self):
        status = {'protocol': 'OP1', 'sim_time_s': 1.25, 'mode': 'MANUAL'}
        self.assertEqual(decode_status(encode_status(status)), status)
        codec = load_operator_codec(load_operator_config(ROOT).codec)
        self.assertEqual(codec.decode_request(codec.encode_request(
            OperatorRequest(9, 'STOP'))), OperatorRequest(9, 'STOP'))

    def test_status_rejects_wrong_version_and_shape(self):
        for value in (b'{}', b'{"protocol":"OP2","sim_time_s":1}', b'[]', b'bad'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                decode_status(value)

    def test_reject_malformed_unknown_nonfinite_and_oversized_sequence(self):
        for data in (b'MOVE 1 .1 .1', b'OP1 -1 STOP', b'OP1 1 NUDGE pan nan fast',
                     b'OP1 2 DRIVE pan 1 fine', b'OP1 3 STOP extra',
                     b'OP1 18446744073709551616 PING', b'\xff'):
            with self.subTest(data=data), self.assertRaises(ValueError):
                decode(data)

    def test_config_rejects_bad_values(self):
        data = json.loads((ROOT / 'config/operator.json').read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'config').mkdir()
            for key, value in [('port', True), ('wheel_pulse_s', 50), ('nudge_deg', 0),
                               ('bind_host', '0.0.0.0'), ('queue_capacity', 5000),
                               ('automatic_tracker_authority', 1)]:
                (root / 'config/operator.json').write_text(json.dumps({**data, key: value}), encoding="utf-8")
                with self.subTest(key=key), self.assertRaises(ValueError):
                    load_operator_config(root)

    def test_zoom_slew_rate_preserves_approved_value(self):
        self.assertEqual(load_operator_config(ROOT).zoom_slew_rate_deg_s, 10.0)

    def test_real_udp_and_console_single_press_no_motion_heartbeat(self):
        source = OperatorSource(replace(load_operator_config(ROOT), port=0))
        port = source.socket.getsockname()[1]
        console = mc.Console('127.0.0.1', port)
        source.publish_status({'protocol': 'OP1', 'sim_time_s': 1.0, 'mode': 'MANUAL'})
        source.start()
        try:
            console.on_key(mc.Key('LEFT'))
            console.send('PING')
            batch = []
            deadline = time.monotonic() + 1
            while len(batch) < 2 and time.monotonic() < deadline:
                batch.extend(source.poll())
                time.sleep(.005)
            self.assertEqual([item.verb for item in batch], ['NUDGE', 'PING'])
            console.receive_status()
            self.assertEqual(console.status['mode'], 'MANUAL')
        finally:
            console.socket.close()
            source.close()

    @unittest.skipIf(sys.platform == "win32", "POSIX pseudo-terminals only; Windows keys are tested via a fake console buffer")
    def test_real_pty_arrows_and_shift_not_vehicle_or_center(self):
        import pty
        master, slave = pty.openpty()
        terminal = os.fdopen(slave, 'r')
        try:
            with patch('sys.stdin', terminal), mc.KeyReader() as reader:
                os.write(master, b'\x1b[D\x1b[1;2A')
                self.assertEqual(reader.read(.1), mc.Key('LEFT'))
                self.assertEqual(reader.read(.1), mc.Key('UP', shift=True))
        finally:
            terminal.close()
            os.close(master)

    def test_console_shift_and_stop_bindings(self):
        console = mc.Console('127.0.0.1', 5800)
        try:
            with patch.object(console, 'send') as send:
                console.on_key(mc.Key.from_char('W'))
                send.assert_called_with('DRIVE', 'throttle', '1', 'fast')
                console.on_key(mc.Key('ESC'))
                send.assert_called_with('STOP')
                console.on_key(mc.Key('h'))
                self.assertIn('stationary', console.local_notice)
                self.assertEqual(send.call_count, 2)
        finally:
            console.socket.close()

    @unittest.skipIf(sys.platform == "win32", "POSIX pseudo-terminals only; Windows keys are tested via a fake console buffer")
    def test_i_variants_through_real_terminal_to_upward_command(self):
        import pty
        master, slave = pty.openpty()
        terminal = os.fdopen(slave, 'r')
        # Exercise Console.on_key without opening another network socket.
        console = object.__new__(mc.Console)
        try:
            with patch('sys.stdin', terminal), mc.KeyReader() as reader, patch.object(console, 'send') as send:
                os.write(master, 'iIıİ'.encode('utf-8'))
                for tier in ('fine', 'fast', 'fine', 'fast'):
                    console.on_key(reader.read(.1))
                    send.assert_called_with('NUDGE', 'tilt', '-1', tier)
        finally:
            terminal.close()
            os.close(master)


SHIFT, LEFT_CTRL = 0x0010, 0x0008
VK_LEFT, VK_UP, VK_ESCAPE, VK_SHIFT, VK_F1 = 0x25, 0x26, 0x1B, 0x10, 0x70


def down(virtual_key: int, char: str = "\x00", state: int = 0, repeat: int = 1):
    return (True, virtual_key, char, state, repeat)


class WindowsKeyTest(unittest.TestCase):
    """The Win32 console branch, driven by a fake input buffer so it runs on every OS."""

    def read_keys(self, records: list) -> list:
        pending = list(records)
        console = type("FakeConsole", (), {"pending": lambda self: len(pending),
                                           "read": lambda self: pending.pop(0)})()
        terminal = type("Tty", (), {"isatty": lambda self: True})()
        keys = []
        with patch.object(sys, "platform", "win32"), patch("sys.stdin", terminal):
            reader = mc.KeyReader(windows_console=console)
            while True:
                key = reader.read(0.0)
                if key is None and not pending:
                    return keys
                keys.append(key)

    def test_arrows_escape_and_letters(self):
        self.assertEqual(self.read_keys([down(VK_UP), down(VK_LEFT), down(VK_ESCAPE, "\x1b"),
                                         down(0x4A, "J", SHIFT), down(0x51, "q")]),
                         [mc.Key("UP"), mc.Key("LEFT"), mc.Key("ESC"), mc.Key("j", shift=True), mc.Key("q")])

    def test_shift_and_ctrl_arrows_keep_their_modifiers(self):
        self.assertEqual(self.read_keys([down(VK_UP, state=SHIFT), down(VK_LEFT, state=LEFT_CTRL)]),
                         [mc.Key("UP", shift=True), mc.Key("LEFT", ctrl=True)])

    def test_releases_modifiers_function_keys_and_other_events_are_skipped(self):
        records = [down(VK_SHIFT, state=SHIFT), None, down(VK_F1),
                   (False, VK_UP, "\x00", SHIFT, 1), down(VK_UP, state=SHIFT)]
        self.assertEqual(self.read_keys(records), [mc.Key("UP", shift=True)])

    def test_repeat_count_yields_each_press(self):
        self.assertEqual(self.read_keys([down(VK_LEFT, state=SHIFT, repeat=3)]),
                         [mc.Key("LEFT", shift=True)] * 3)

    def test_turkish_dotted_capital_i_is_shifted_i(self):
        self.assertEqual(self.read_keys([down(0x49, "İ", SHIFT)]), [mc.Key("i", shift=True)])

    def test_non_interactive_stdin_is_refused(self):
        terminal = type("Pipe", (), {"isatty": lambda self: False})()
        with patch.object(sys, "platform", "win32"), patch("sys.stdin", terminal):
            with self.assertRaises(SystemExit):
                mc.KeyReader()

    @unittest.skipUnless(sys.platform == "win32", "needs the Win32 console API")
    def test_a_tty_that_is_not_a_console_is_refused(self):
        # NUL passes isatty() on Windows but has no console input buffer.
        terminal = type("Tty", (), {"isatty": lambda self: True})()
        with patch("sys.stdin", terminal), patch.object(terminal_keys, "is_console_handle", return_value=False):
            with self.assertRaises(SystemExit) as refused:
                mc.KeyReader()
        self.assertIn("interactive terminal", str(refused.exception))


class _Output(io.StringIO):
    def __init__(self, tty):
        super().__init__()
        self.tty = tty

    def isatty(self):
        return self.tty


def display_status(**overrides):
    state = {
        "protocol": "OP1", "sim_time_s": 12.5, "mode": "TRACKER",
        "manual_age_s": 0.02, "pan_deg": 361.25, "tilt_deg": -4.5,
        "target_deg": [362.0, -4.0], "commanded_rate_deg_s": [2.5, -1.25],
        "wheel_rates_rad_s": [0.5, 0.7], "centering": False,
        "safety_state": "active", "camera_id": 2, "active_camera_id": 2,
        "actual_fov_deg": {"1": 69.2, "2": 39.5, "3": 8.0},
        "requested_fov_deg": {"1": 60.0, "2": 30.0, "3": 8.0},
        "tracking_valid": True, "metadata_fresh": True, "tracker_packet_age_s": 0.04,
        "metadata_age_s": 0.06, "tracking_frame_seq": 42,
        "gyro_enabled": True, "feedforward_valid": True,
        "tracking_error_deg": [0.4, -0.3], "pid_saturated": False,
        "authority_policy": "AUTOMATIC", "authority_reason": "valid target acquired",
        "auto_tracker_armed": False, "tracker_signal_valid": True,
        "offset_px": [16.0, -2.0], "offset_bounds_px": [160.0, 128.0],
        "offset_deg": [2.1, -0.3],
        "notice": {"seq": 4, "level": "info", "text": "tracking active"},
        "health": {"streams_active": 8, "streams_expected": 8,
                   "queue_drops": 0, "consumer_errors": 0,
                   "max_queue_depth": 1, "max_queue_capacity": 256,
                   "malformed_inputs": 0, "video_frames_sent": 75,
                   "telemetry_datagrams_sent": 400, "warning": ""},
    }
    state.update(overrides)
    return state


class DisplayTest(unittest.TestCase):
    def test_static_region_contains_keys_modes_endpoints_and_identity(self):
        text = "\n".join(static_information(DisplayContext(
            "127.0.0.1:5800", "127.0.0.1:5820",
            "worlds/multi_drone.wbt", "R2025a pinned abc123",
            "baseline_25fps: 8 ms / 25 fps", "outputs/tests/manual_status")))
        for expected in ("arrows/IJKL", "WASD", "MANUAL", "TRACKER",
                         "127.0.0.1:5800", "127.0.0.1:5820",
                         "multi_drone.wbt", "R2025a pinned abc123"):
            self.assertIn(expected, text)
        self.assertIn("EXPLICIT authority", "\n".join(static_information(
            replace(DisplayContext("127.0.0.1:5800"),
                    authority_policy="EXPLICIT"))))

    def test_context_uses_reported_policy_not_the_profile_text(self):
        identity = {"profile": "baseline_25fps: 8 ms / 25 fps"}
        self.assertEqual(context_from_status("127.0.0.1:5800", {
            "identity": identity, "authority_policy": "explicit"}).authority_policy, "EXPLICIT")
        self.assertEqual(context_from_status("127.0.0.1:5800", {
            "identity": identity}).authority_policy, "AUTOMATIC")

    def test_dynamic_region_contains_every_required_live_field(self):
        text = "\n".join(dynamic_status(
            display_status(), connected=True, zoom_camera=1,
            latest_notice="[INFO] tracking active", latest_warning="--"))
        for expected in ("link OK", "TRACKER [AUTOMATIC]", "active camera 2",
                         "FOV 39.50° -> 30.00°", "+361.25", "+2.50",
                         "centre idle", "TARGET VALID / METADATA FRESH",
                         "frame 42", "gyro ON", "feedforward READY", "+16.00 / ±160.00 px",
                         "PID normal", "wheels L +0.50", "workers 8/8",
                         "drops 0", "ALERT"):
            self.assertIn(expected, text)

    def test_complete_layout_fits_a_standard_eighty_by_twenty_four_terminal(self):
        static = static_information(DisplayContext(
            "127.0.0.1:5800", "127.0.0.1:5820",
            "worlds/multi_drone.wbt", "Webots R2025a nightly abc123",
            "baseline_25fps: 8 ms / 25 fps", "outputs/tests/gui"))
        dynamic = dynamic_status(
            display_status(), connected=True, zoom_camera=1,
            latest_notice="[INFO] target acquired — Tracker authority automatic",
            latest_warning="--")
        self.assertEqual(len(static) + 1 + len(dynamic), 24)
        self.assertLessEqual(max(map(len, static + dynamic)), 79)

    def test_tty_updates_in_place_at_bounded_rate_without_reprinting_static(self):
        output = _Output(True)
        now = [0.0]
        display = TerminalDisplay(
            "127.0.0.1:5800", refresh_hz=5, non_tty_interval_s=10,
            stream=output, clock=lambda: now[0], size_provider=lambda: (100, 30))
        display.start()
        for index in range(100):
            now[0] = index * .01
            display.update(display_status(sim_time_s=now[0]), connected=True, zoom_camera=1)
        text = output.getvalue()
        self.assertEqual(text.count("EO SENSOR TOWER — OPERATOR CONTROL"), 1)
        self.assertLessEqual(text.count("LIVE"), 6)
        self.assertIn("\x1b[10;1H\x1b[2K", text)
        self.assertIn("\x1b[1m\x1b[32mLIVE\x1b[0m", text)

    def test_resize_redraws_static_and_cleanup_restores_terminal(self):
        output = _Output(True)
        size = [100, 30]
        display = TerminalDisplay(
            "127.0.0.1:5800", refresh_hz=5, non_tty_interval_s=10,
            stream=output, size_provider=lambda: tuple(size))
        display.start()
        display.update({}, connected=False, zoom_camera=1)
        size[:] = [80, 24]
        display.update({}, connected=False, zoom_camera=1)
        display.close()
        text = output.getvalue()
        self.assertEqual(text.count("EO SENSOR TOWER — OPERATOR CONTROL"), 2)
        self.assertTrue(text.endswith("\x1b[?25h\x1b[?1049l"))

    def test_non_tty_is_plain_bounded_and_change_driven(self):
        output = _Output(False)
        now = [0.0]
        display = TerminalDisplay(
            "127.0.0.1:5800", refresh_hz=5, non_tty_interval_s=10,
            stream=output, clock=lambda: now[0])
        display.start()
        state = display_status()
        for index in range(100):
            now[0] = index * .01
            display.update({**state, "sim_time_s": now[0], "pan_deg": index,
                            "notice": {"seq": index, "level": "info",
                                       "text": "repeated drive pulse"}},
                           connected=True, zoom_camera=1)
        before = len(output.getvalue().splitlines())
        display.update({**state, "mode": "MANUAL"}, connected=True, zoom_camera=1)
        text = output.getvalue()
        self.assertEqual(before, 2)  # startup plus one status line
        self.assertEqual(len(text.splitlines()), 3)
        self.assertNotIn("\x1b", text)
        self.assertIn("authority MANUAL", text)

    def test_latest_warning_survives_later_information_notice(self):
        output = _Output(True)
        display = TerminalDisplay(
            "127.0.0.1:5800", refresh_hz=5, non_tty_interval_s=10,
            stream=output, size_provider=lambda: (120, 30))
        display.start()
        display.update(display_status(notice={"seq": 5, "level": "warning",
                                             "text": "manual: stale sequence"}),
                       connected=True, zoom_camera=1, force=True)
        display.update(display_status(notice={"seq": 6, "level": "info",
                                             "text": "authority tracker"}),
                       connected=True, zoom_camera=1, force=True)
        self.assertEqual(display.latest_warning,
                         "[WARNING] manual: stale sequence")
        self.assertIn("manual: stale sequence", output.getvalue())

    @unittest.skipIf(sys.platform == "win32", "POSIX pseudo-terminals only; Windows keys are tested via a fake console buffer")
    def test_split_utf8_character_preserves_following_arrow(self):
        import pty
        master, slave = pty.openpty()
        terminal = os.fdopen(slave, 'r')
        try:
            with patch('sys.stdin', terminal), mc.KeyReader() as reader:
                os.write(master, b'\xc4')
                self.assertIsNone(reader.read(.1))
                os.write(master, b'\xb0\x1b[A')
                self.assertEqual(reader.read(.1), mc.Key('i', shift=True))
                self.assertEqual(reader.read(.1), mc.Key('UP'))
        finally:
            terminal.close()
            os.close(master)

    @unittest.skipIf(sys.platform == "win32", "POSIX pseudo-terminals only; Windows keys are tested via a fake console buffer")
    def test_malformed_utf8_does_not_swallow_stop(self):
        import pty
        master, slave = pty.openpty()
        terminal = os.fdopen(slave, 'r')
        try:
            with patch('sys.stdin', terminal), mc.KeyReader() as reader:
                os.write(master, b'\xc4 ')
                self.assertIsNone(reader.read(.1))
                self.assertEqual(reader.read(.1), mc.Key(' '))
        finally:
            terminal.close()
            os.close(master)

if __name__ == '__main__':
    unittest.main()
