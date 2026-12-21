"""Operator station: key map, measurement session, station state, display and launcher."""
from __future__ import annotations

import importlib.util
import io
import math
import os
import subprocess
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_runtime import preflight
from eo_tracking.config import load_tracking_config
from eo_tracking.producer import MeasurementProducer
import manual_control.app as mc
from manual_control.status_display import DisplayContext, TerminalDisplay, dynamic_status
from manual_control.terminal_keys import Key
from eo_network import wire
from operator_station.keys import key_label, station_action, window_key
from operator_station.laser import FrameTree, laser_pixel
from operator_station.telemetry_receiver import (
    Received, TelemetryEndpoint, TelemetryReceiver, load_client_decoder, load_telemetry_endpoint,
)
from eo_network import protocol as proto
from eo_network.protocols.eot1 import Eot1TelemetryProtocol
from eo_network.protocols.example_timestamped import LrfPacket, encode_lrf
from eo_runtime.geometry import load_tower_geometry
from operator_station.session import AcquisitionError, MeasurementSession
from operator_station.station import (
    Station, acquisition_box, station_compact, station_information,
)
from tracker.config import load_config
from tracker.metadata_receiver import CameraMetadata

CONFIG = load_config(ROOT / "example_apps/tracker/config/tracker.yaml", ROOT)


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


class Box:
    def __init__(self, x, y, width, height):
        self.x, self.y, self.width, self.height = x, y, width, height

    @property
    def center(self):
        return self.x + self.width / 2, self.y + self.height / 2


class FakeTracker:
    def __init__(self, box):
        self.box = box

    def update(self, image):
        return self.box


class Metadata:
    """Frames whose capture metadata has arrived, keyed like MetadataReceiver."""

    def __init__(self):
        self.frames = {}

    def add(self, camera_id, rtp_timestamp, sequence, sim_time_ns, fov=0.9):
        self.frames[(camera_id, rtp_timestamp)] = CameraMetadata(
            camera_id, rtp_timestamp, sim_time_ns, sequence, fov)

    def get(self, camera_id, rtp_timestamp):
        return self.frames.pop((camera_id, rtp_timestamp), None)


def make_session(clock=None, send_ok=True, factory=None):
    sent = []

    def send(measurement):
        sent.append(measurement)
        return send_ok

    trackers = []

    def default_factory(algorithm, image, box):
        tracker = FakeTracker(Box(*box))
        trackers.append(tracker)
        return tracker

    producer = MeasurementProducer(load_tracking_config(ROOT), CONFIG.width_px, CONFIG.height_px)
    session = MeasurementSession(producer, send, factory or default_factory,
                                 width_px=CONFIG.width_px, height_px=CONFIG.height_px,
                                 stale_timeout_s=CONFIG.selected_video_stale_timeout_s,
                                 clock=clock or Clock())
    return session, sent, trackers


class KeyMapTests(unittest.TestCase):
    def test_station_keys(self):
        cases = {
            "1": ("camera", 1), "2": ("camera", 2), "3": ("camera", 3),
            "\r": ("acquire", 0), "\n": ("acquire", 0),
            "\x7f": ("clear", 0), "\b": ("clear", 0),
            "[": ("box", -1), "]": ("box", 1), "\t": ("algorithm", 0), "g": ("gyro", 0),
            "+": ("zoom", 1), "=": ("zoom", 1), "-": ("zoom", -1), "_": ("zoom", -1),
        }
        for name, (kind, value) in cases.items():
            with self.subTest(key=repr(name)):
                action = station_action(Key(name))
                self.assertEqual((action.kind, action.value), (kind, value))
        self.assertEqual(station_action(Key("g", shift=True)).kind, "gyro")

    def test_every_other_console_key_goes_to_the_manual_console(self):
        for name in ("UP", "DOWN", "LEFT", "RIGHT", "i", "j", "k", "l", "w", "a", "s", "d",
                     "x", "c", "r", "m", "t", "5", "h", " ", "ESC", "q"):
            with self.subTest(key=name):
                self.assertIsNone(station_action(Key(name)))

    def test_window_accepts_only_safety_keys(self):
        self.assertEqual(window_key(32), Key(" "))
        self.assertEqual(window_key(27), Key("ESC"))
        self.assertEqual(window_key(ord("q")).name, "q")
        self.assertEqual(window_key(ord("Q")).name, "q")
        for code in (255, 13, ord("a"), ord("x"), ord("1"), ord("t")):
            self.assertIsNone(window_key(code))

    def test_labels(self):
        self.assertEqual(key_label(Key("\r")), "Enter")
        self.assertEqual(key_label(Key("UP", shift=True)), "Shift+UP")
        self.assertEqual(key_label(Key("w")), "W")
        self.assertEqual(key_label(Key(" ")), "Space")


class SessionTests(unittest.TestCase):
    def test_idle_frame_reports_metadata_as_an_invalid_placeholder(self):
        session, sent, _ = make_session()
        metadata = Metadata()
        session.on_selected_frame(2, 1000, image=object())
        self.assertFalse(session.match(metadata, list, True))  # metadata not yet arrived
        metadata.add(2, 1000, sequence=7, sim_time_ns=40_000_000)
        self.assertTrue(session.match(metadata, list, True))
        self.assertEqual(len(sent), 1)
        self.assertFalse(sent[0].tracking_valid)
        self.assertEqual((sent[0].camera_id, sent[0].frame_seq), (2, 7))
        self.assertEqual(sent[0].position_error_x, 0.0)

    def test_tracking_sends_the_tracker_centre_with_increasing_sequence(self):
        session, sent, _ = make_session()
        metadata = Metadata()
        session.acquire(object(), (300, 236, 40, 40), "csrt")
        self.assertEqual(session.state, "TRACKING")
        session._tracker.box = Box(400, 236, 40, 40)  # moved right of centre
        session.on_selected_frame(1, 2000, object())
        metadata.add(1, 2000, sequence=8, sim_time_ns=80_000_000)
        session.match(metadata, list, True)
        measurement = sent[-1]
        self.assertTrue(measurement.tracking_valid)
        self.assertGreater(measurement.position_error_x, 0.0)
        self.assertEqual(session.box, (400, 236, 40, 40))
        self.assertGreater(measurement.seq, session.seq - 1)

    def test_clear_invalidates_the_last_matched_frame_not_a_new_capture(self):
        session, sent, _ = make_session()
        metadata = Metadata()
        session.acquire(object(), (300, 236, 40, 40), "csrt")
        session.on_selected_frame(1, 3000, object())
        metadata.add(1, 3000, sequence=9, sim_time_ns=120_000_000)
        session.match(metadata, list, True)
        last = sent[-1]
        session.clear("operator_clear")
        invalidation = sent[-1]
        self.assertFalse(invalidation.tracking_valid)
        self.assertEqual((invalidation.sim_time_ns, invalidation.frame_seq),
                         (last.sim_time_ns, last.frame_seq))
        self.assertGreater(invalidation.seq, last.seq)
        self.assertEqual((session.state, session.reason), ("IDLE", "operator_clear"))
        self.assertEqual(session.counters["invalidations"], 1)

    def test_tracker_loss_and_stale_inputs_mark_the_track_lost(self):
        clock = Clock()
        session, _, _ = make_session(clock)
        session.acquire(object(), (300, 236, 40, 40), "csrt")
        session._tracker.box = None
        session.on_selected_frame(1, 1, object())
        self.assertEqual((session.state, session.reason), ("LOST", "tracking_lost"))
        self.assertEqual(session.counters["losses"], 1)

        session.acquire(object(), (300, 236, 40, 40), "csrt")
        clock.now += CONFIG.selected_video_stale_timeout_s + 0.01
        session.check_stale()
        self.assertEqual((session.state, session.reason), ("LOST", "selected_video_stale"))

        session.acquire(object(), (300, 236, 40, 40), "csrt")
        clock.now += CONFIG.selected_video_stale_timeout_s + 0.01
        session.on_selected_frame(1, 2, object())  # video fresh, metadata never matched
        session.check_stale()
        self.assertEqual((session.state, session.reason), ("LOST", "camera_metadata_stale"))

    def test_refused_acquisition_leaves_the_track_lost(self):
        def refuse(algorithm, image, box):
            raise AcquisitionError("tracker box is too small.")
        session, _, _ = make_session(factory=refuse)
        with self.assertRaises(AcquisitionError):
            session.acquire(object(), (0, 0, 4, 4), "csrt")
        self.assertEqual((session.state, session.reason, session.tracking),
                         ("LOST", "acquisition_failed", False))

    def test_dropped_sends_are_counted(self):
        session, _, _ = make_session(send_ok=False)
        metadata = Metadata()
        session.on_selected_frame(1, 5, object())
        metadata.add(1, 5, sequence=1, sim_time_ns=1)
        session.match(metadata, list, True)
        self.assertEqual(session.counters["send_dropped"], 1)


class RecordingConsole(mc.Console):
    """The real console key map; requests are recorded instead of sent."""

    def __init__(self):
        super().__init__("127.0.0.1", 5800)
        self.socket.close()
        self.requests = []

    def send(self, verb, *args):
        self.requests.append((verb, *args))


class StationTests(unittest.TestCase):
    def setUp(self):
        self.console = RecordingConsole()
        self.session, self.sent, _ = make_session()
        self.rows, self.notes = [], []
        self.station = Station(self.console, self.session, CONFIG, algorithm="csrt",
                               gyro_enabled=True, record=self.rows.append,
                               note=lambda level, text: self.notes.append((level, text)))

    def press(self, name, shift=False):
        return self.station.handle_key(Key(name, shift=shift))

    def track(self):
        self.station.image = object()
        self.press("\r")
        self.assertEqual(self.session.state, "TRACKING")

    def test_console_keys_keep_their_manual_console_meaning(self):
        self.track()
        self.press("LEFT")
        self.press("w", shift=True)
        self.press("x")
        self.press("m")
        self.assertEqual(self.console.requests, [
            ("NUDGE", "pan", "1", "fine"), ("DRIVE", "throttle", "1", "fast"),
            ("HALT",), ("MODE", "MANUAL")])
        self.assertEqual(self.session.state, "TRACKING")  # X halts the vehicle, not the track

    def test_stop_keys_request_all_stop_and_clear_the_track(self):
        for name in (" ", "ESC"):
            with self.subTest(key=name):
                self.track()
                self.assertTrue(self.press(name))
                self.assertEqual(self.console.requests[-1], ("STOP",))
                self.assertEqual((self.session.state, self.session.reason), ("IDLE", "operator_stop"))
        self.track()
        self.assertFalse(self.press("q"))
        self.assertEqual(self.console.requests[-1], ("STOP",))
        self.assertEqual(self.station.operator_stops, 3)

    def test_camera_selection_drives_zoom_on_every_camera(self):
        # A fixed camera's refusal is covered in test_camera_layouts.StationTests.
        self.press("2")
        self.press("+")
        self.assertEqual(self.console.camera, 2)
        self.assertEqual(self.console.requests[-1], ("ZOOM", "2", "1"))
        self.press("3")
        self.press("-")
        self.assertEqual((self.station.selected, self.console.camera), (3, 3))
        self.assertEqual(self.console.requests[-1], ("ZOOM", "3", "-1"))

    def test_camera_change_clears_the_track_and_the_stale_image(self):
        self.track()
        other = 1 if self.station.selected != 1 else 2
        self.press(str(other))
        self.assertIsNone(self.station.image)
        self.assertEqual(self.session.reason, "camera_changed")

    def test_acquire_needs_a_frame_and_uses_the_centred_box(self):
        self.press("\r")
        self.assertEqual(self.session.state, "IDLE")
        self.assertIn("no frame", self.notes[-1][1])
        self.track()
        size = CONFIG.acquisition_box_initial_px
        self.assertEqual(self.session.box, tuple(map(float, acquisition_box(
            CONFIG.width_px, CONFIG.height_px, size))))

    def test_box_algorithm_and_gyro_keys(self):
        self.track()
        self.press("]")
        self.assertEqual(self.station.box_sizes[self.station.selected],
                         CONFIG.acquisition_box_initial_px + CONFIG.acquisition_box_key_step_px)
        self.assertEqual(self.session.reason, "box_changed")
        self.track()
        self.press("\t")
        self.assertEqual((self.station.algorithm, self.session.reason), ("kcf", "algorithm_changed"))
        self.track()
        self.press("g")
        self.assertFalse(self.station.gyro_enabled)
        self.assertEqual(self.session.state, "TRACKING")  # gyro restarts feedforward only
        for _ in range(100):
            self.press("[")
        self.assertEqual(self.station.box_sizes[self.station.selected], CONFIG.acquisition_box_min_px)

    def test_backspace_clears_and_every_key_is_logged(self):
        self.track()
        self.press("\x7f")
        self.assertEqual(self.session.reason, "operator_clear")
        keys = [row["key"] for row in self.rows if row["event"] == "operator_key"]
        self.assertEqual(keys, ["Enter", "Backspace"])
        self.assertEqual(self.rows[-1]["track_state"], "IDLE")

    def test_poll_records_track_link_and_authority_transitions(self):
        self.track()
        self.station.poll({}, False)
        self.assertEqual((self.rows[-1]["event"], self.rows[-1]["reason"]), ("link", "waiting"))
        self.assertTrue(self.station.poll({"mode": "MANUAL", "authority_reason": "waiting"}, True))
        self.assertTrue(self.station.poll({"mode": "TRACKER", "authority_reason": "valid target acquired"}, True))
        self.session._tracker.box = None
        self.session.on_selected_frame(1, 1, object())
        self.station.poll({"mode": "MANUAL", "authority_reason": "target cleared or lost"}, False)
        events = [(row["event"], row["reason"]) for row in self.rows if row["event"] != "operator_key"]
        self.assertIn(("track_state", "operator_acquire"), events)
        self.assertIn(("link", "connected"), events)
        self.assertIn(("authority", "valid target acquired"), events)
        self.assertIn(("track_state", "tracking_lost"), events)
        self.assertIn(("link", "lost"), events)
        self.assertTrue(self.station.tracker_authority_seen and self.station.link_connected_seen)
        self.assertIn("track lost", self.notes[-1][1])

    def test_status_rows_fit_and_name_the_loss_reason(self):
        self.track()
        self.session.clear("camera_metadata_stale", "LOST")
        rows = self.station.rows()
        self.assertEqual([row.split()[0] for row in rows], ["LRF", "STATION", "CLIENT"])
        self.assertIn("track LOST camera_metadata_stale", rows[1])
        self.assertLessEqual(max(map(len, rows)), 79)


def lrf_datagram(seq, range_m, in_range=True, sim_time_ns=None, message_type=wire.MessageType.LRF_RANGE):
    return wire.encode(message_type, seq, seq * 40_000_000 if sim_time_ns is None else sim_time_ns,
                       0, wire.encode_lrf(range_m, in_range))


GEOMETRY = load_tower_geometry(ROOT)


def geometry_datagram(seq=1, geometry=GEOMETRY):
    record = proto.TelemetryRecord(proto.KIND_SENSOR_GEOMETRY, "sensor_geometry", seq, 8_000_000, 720, geometry)
    (datagram,) = Eot1TelemetryProtocol().encode(record)
    return datagram.payload


class TelemetryReceiverTests(unittest.TestCase):
    def receiver(self, channel="lrf_range", kind=proto.KIND_LRF, decode=None):
        receiver = TelemetryReceiver(TelemetryEndpoint(channel, "127.0.0.1", 0, True),
                                     decode or load_client_decoder(ROOT)[1], kind, clock=Clock())
        self.addCleanup(receiver.close)
        return receiver

    def test_decodes_with_the_configured_codec_and_counts_everything_else(self):
        self.assertEqual(load_client_decoder(ROOT)[0], "eot1")
        receiver = self.receiver()
        receiver.ingest(lrf_datagram(10, 152.35))
        received = receiver.latest()
        self.assertEqual((received.record.seq, received.record.sim_time_ns), (10, 400_000_000))
        self.assertAlmostEqual(received.record.values.range_m, 152.35, places=6)
        receiver.ingest(b"garbage")
        self.assertEqual(receiver.diagnostics()["last_error"], "short_datagram")
        receiver.ingest(geometry_datagram())                       # valid EOT1, wrong channel
        self.assertEqual(receiver.diagnostics()["last_error"], "wrong_kind")
        self.assertEqual((receiver.malformed, receiver.latest().record.seq), (2, 10))

    def test_a_custom_codec_changes_what_the_station_reads(self):
        with patch.dict(os.environ, {"EO_NETWORK_PROTOCOL": "eo_network.protocols.example_timestamped:TimestampedLrfProtocol"}):
            spec, decode = load_client_decoder(ROOT)
        self.assertIn("TimestampedLrfProtocol", spec)
        receiver = self.receiver(decode=decode)
        receiver.ingest(encode_lrf(LrfPacket(3, 120_000_000, 77.5, True)))   # ELRF bytes
        self.assertEqual(receiver.latest().record.values.range_m, 77.5)
        receiver.ingest(lrf_datagram(4, 1.0))                                # EOT1 is now wrong
        self.assertEqual(receiver.diagnostics()["last_error"], "bad_length")
        broken = self.receiver(decode=lambda data, channel: 1 / 0)
        broken.ingest(b"x")                                                  # codec bug: counted, not fatal
        self.assertEqual(broken.diagnostics()["last_error"], "protocol_exception: ZeroDivisionError")

    def test_gaps_reordering_and_simulator_restart(self):
        receiver = self.receiver()
        receiver.ingest(lrf_datagram(100, 5.0))
        receiver.ingest(lrf_datagram(103, 6.0))      # 101 and 102 lost
        receiver.ingest(lrf_datagram(102, 4.0))      # late: must not replace 103
        self.assertEqual((receiver.latest().record.seq, receiver.sequence_gaps), (103, 1))
        receiver.ingest(lrf_datagram(1, 7.0))        # far behind: a restarted simulator
        self.assertEqual(receiver.latest().record.seq, 1)

    def test_real_udp_geometry_reaches_the_latest_record(self):
        probe = __import__("socket").socket(2, 2)
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
        probe.close()
        receiver = TelemetryReceiver(TelemetryEndpoint("sensor_geometry", "127.0.0.1", port, True),
                                     load_client_decoder(ROOT)[1], proto.KIND_SENSOR_GEOMETRY)
        self.addCleanup(receiver.close)
        receiver.start()
        sender = __import__("socket").socket(2, 2)
        self.addCleanup(sender.close)
        import time as _time
        deadline = _time.monotonic() + 2.0
        while receiver.latest() is None and _time.monotonic() < deadline:
            sender.sendto(geometry_datagram(), ("127.0.0.1", port))
            _time.sleep(0.02)
        self.assertEqual(receiver.latest().record.values, GEOMETRY)

    def test_endpoints_come_from_the_network_config(self):
        self.assertEqual(load_telemetry_endpoint(ROOT, "lrf_range"), TelemetryEndpoint("lrf_range", "127.0.0.1", 5712, True))
        self.assertEqual(load_telemetry_endpoint(ROOT, "sensor_geometry").port, 5715)


class FakeReceiver:
    def __init__(self, values=None, received_s=100.0, kind=proto.KIND_LRF, **diagnostics):
        self.received = None if values is None else Received(
            proto.TelemetryRecord(kind, "x", 7, 1, 0, values), received_s)
        self.values = {"received": 3, "malformed": 0, "sequence_gaps": 0, "last_error": None,
                       "fatal_error": None, **diagnostics}

    def latest(self):
        return self.received

    def diagnostics(self):
        return dict(self.values)


def lrf(range_m, ok=True, received_s=100.0):
    return FakeReceiver(proto.LrfValues(range_m, ok), received_s)


def geometry_receiver(geometry=GEOMETRY):
    return FakeReceiver(geometry, kind=proto.KIND_SENSOR_GEOMETRY)


def moved_lrf(y_m):
    frames = tuple(replace(frame, translation_m=(0.105, y_m, -0.03)) if frame.name == "lrf_range" else frame
                   for frame in GEOMETRY.frames)
    return replace(GEOMETRY, version=GEOMETRY.version + 1, frames=frames)


class LaserTests(unittest.TestCase):
    def test_projection_uses_published_mounts(self):
        tree = FrameTree(GEOMETRY)
        fov = math.radians(70)
        focal = 320 / math.tan(fov / 2)
        u, v = laser_pixel(tree, "cam1", "lrf_range", 10.0, fov, 640, 512, {})
        self.assertAlmostEqual(u, 320.0, places=9)
        self.assertAlmostEqual(v, 256 + focal * 0.06 / 10.0, places=9)   # 6 cm below camera 1
        self.assertEqual(laser_pixel(tree, "cam1", "lrf_range", None, fov, 640, 512, {}), (320.0, 256.0))
        u3, v3 = laser_pixel(tree, "cam3", "lrf_range", 10.0, math.radians(8), 640, 512, {})
        self.assertLess(u3, 320)                                         # LRF is left of camera 3
        self.assertGreater(v3, 256)
        # Joint angles cancel for sensors on the same body.
        turned = laser_pixel(tree, "cam1", "lrf_range", 10.0, fov, 640, 512, {"pan": 1.0, "tilt": -0.5})
        self.assertAlmostEqual(turned[0], u, places=9)
        self.assertAlmostEqual(turned[1], v, places=9)

    def test_a_structure_change_moves_the_mark_with_no_client_change(self):
        fov = math.radians(70)
        before = laser_pixel(FrameTree(GEOMETRY), "cam1", "lrf_range", 5.0, fov, 640, 512, {})
        after = laser_pixel(FrameTree(moved_lrf(0.2)), "cam1", "lrf_range", 5.0, fov, 640, 512, {})
        focal = 320 / math.tan(fov / 2)
        self.assertAlmostEqual(before[0] - after[0], focal * 0.2 / 5.0, places=9)  # +Y is image left

    def test_points_behind_the_camera_are_not_drawn(self):
        frames = tuple(replace(frame, rotation_xyzw=(0.0, 0.0, 1.0, 0.0)) if frame.name == "lrf_range" else frame
                       for frame in GEOMETRY.frames)                     # LRF turned backwards
        tree = FrameTree(replace(GEOMETRY, frames=frames))
        self.assertIsNone(laser_pixel(tree, "cam1", "lrf_range", 50.0, 1.2, 640, 512, {}))


class LrfRowTests(unittest.TestCase):
    def station(self, lrf_receiver, geometry=None, clock=None):
        self.session, _, _ = make_session()
        self.rows, self.notes = [], []
        return Station(RecordingConsole(), self.session, CONFIG, algorithm="csrt", gyro_enabled=True,
                       record=self.rows.append, note=lambda level, text: self.notes.append((level, text)),
                       lrf=lrf_receiver, lrf_max_range_m=2000.0, lrf_stale_s=0.2, geometry=geometry,
                       clock=clock or Clock())

    def test_row_states(self):
        cases = [
            (None, "stream disabled"),
            (FakeReceiver(), "waiting for range"),
            (FakeReceiver(last_error="bad_crc"), "waiting for range (last error bad_crc)"),
            (lrf(152.349), "range 152.35 m | fresh 0.00s | rx 3 | gaps 0 | bad 0"),
            (lrf(2000.0), "range no return (max 2000 m)"),
            (lrf(-1.0, False), "-1.00 m OUT OF RANGE"),
            (FakeReceiver(proto.LrfValues(5.0, True), fatal_error="socket closed"), "receiver failed: socket closed"),
        ]
        for receiver, expected in cases:
            with self.subTest(expected=expected):
                row = self.station(receiver).rows()[0]
                self.assertTrue(row.startswith("LRF"))
                self.assertIn(expected, row)
                self.assertLessEqual(len(row), 79)

    def test_stale_reading_is_marked_and_logged_with_events(self):
        clock = Clock()
        station = self.station(lrf(88.0), clock=clock)
        clock.now += 0.5
        self.assertIn("STALE 0.50s", station.rows()[0])
        station.event("probe")
        self.assertEqual(self.rows[-1]["lrf_range_m"], 88.0)

    def test_client_row_names_the_geometry(self):
        self.assertIn("geometry waiting", self.station(lrf(1.0), FakeReceiver(kind=proto.KIND_SENSOR_GEOMETRY)).rows()[2])
        row = self.station(lrf(1.0), geometry_receiver()).rows()[2]
        self.assertIn(f"geometry {GEOMETRY.version:08x} 10 frames", row)
        self.assertLessEqual(len(row), 79)

    def test_laser_mark_states_and_reasons(self):
        station = self.station(lrf(10.0))
        self.assertEqual(station.laser_mark(), (None, "laser mark waiting for geometry"))
        station = self.station(lrf(10.0), geometry_receiver())
        self.assertEqual(station.laser_mark(), (None, "laser mark waiting for camera FOV"))
        self.session.fov_rad[station.selected] = math.radians(70)
        mark, note = station.laser_mark()
        self.assertEqual((mark.state, mark.range_m, note), ("hit", 10.0, ""))
        station = self.station(lrf(2000.0), geometry_receiver())
        self.session.fov_rad[station.selected] = math.radians(70)
        mark, _ = station.laser_mark()
        self.assertEqual((mark.state, round(mark.u, 6), round(mark.v, 6)), ("no_return", 320.0, 256.0))
        clock = Clock()
        station = self.station(lrf(10.0, received_s=clock.now), geometry_receiver(), clock)
        self.session.fov_rad[station.selected] = math.radians(70)
        clock.now += 1.0
        self.assertEqual(station.laser_mark()[0].state, "stale")

    def test_off_target_warning_names_the_offset(self):
        station = self.station(lrf(10.0), geometry_receiver())
        self.session.fov_rad[station.selected] = math.radians(70)
        station.image = object()
        station.handle_key(Key("\r"))                          # centred box contains the laser
        station.poll({"mode": "TRACKER", "offset_px": [0.0, 0.0]}, True)
        self.assertIsNone(station.laser_warning)
        self.session.box = (500.0, 400.0, 40.0, 40.0)           # target held away from the laser
        station.poll({"mode": "TRACKER", "offset_px": [180.0, 144.0]}, True)
        self.assertEqual(station.laser_warning, "offset set: laser off target (R zeroes it)")
        self.assertEqual(self.notes[-1], ("warning", "offset set: laser off target (R zeroes it)"))
        station.poll({"mode": "TRACKER", "offset_px": [0.0, 0.0]}, True)
        self.assertEqual(station.laser_warning, "laser off target")
        self.session.box = (300.0, 236.0, 40.0, 40.0)
        station.poll({"mode": "TRACKER", "offset_px": [0.0, 0.0]}, True)
        self.assertIsNone(station.laser_warning)
        targets = [row["reason"] for row in self.rows if row["event"] == "laser_target"]
        self.assertEqual(targets, ["offset set: laser off target (R zeroes it)", "laser off target", "on target"])
        self.assertIn("geometry", [row["event"] for row in self.rows])

    def test_station_preflight_checks_the_telemetry_ports_and_decoder(self):
        config = ROOT / "example_apps/tracker/config/tracker.yaml"
        with patch.object(preflight, "check_tracker"), patch.object(preflight, "require_free_endpoints") as free:
            preflight.check_station(ROOT, config, headless=True)
        free.assert_called_once_with([("127.0.0.1", 5712), ("127.0.0.1", 5715)])

    def test_station_preflight_refuses_a_held_geometry_port(self):
        import socket
        config = ROOT / "example_apps/tracker/config/tracker.yaml"
        holder = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(holder.close)
        try:
            holder.bind(("127.0.0.1", 5715))
        except OSError:
            self.skipTest("port 5715 is in use")
        # Each tower has its own geometry copy, so a held port is a real conflict.
        with patch.object(preflight, "check_tracker"), self.assertRaisesRegex(ValueError, "5715"):
            preflight.check_station(ROOT, config, headless=True)


class _Output(io.StringIO):
    def __init__(self, tty):
        super().__init__()
        self.tty = tty

    def isatty(self):
        return self.tty


STATUS = {
    "protocol": "OP1", "sim_time_s": 12.5, "mode": "MANUAL", "pan_deg": 1.0, "tilt_deg": -2.0,
    "authority_policy": "AUTOMATIC", "authority_reason": "waiting for target acquisition",
    "auto_tracker_armed": True, "offset_px": [0.0, 0.0],
    "notice": {"seq": 1, "level": "info", "text": "ready"},
}


class DisplayTests(unittest.TestCase):
    def setUp(self):
        self.context = DisplayContext("127.0.0.1:5800", "127.0.0.1:5820", "worlds/multi_drone.wbt",
                                      "Webots R2025a nightly abc123", "baseline_25fps: 8 ms / 25 fps",
                                      "outputs/tests/gui")
        console = RecordingConsole()
        session, _, _ = make_session()
        self.rows = Station(console, session, CONFIG, algorithm="csrt", gyro_enabled=True,
                            record=lambda row: None, note=lambda level, text: None).rows()

    def test_station_layout_fits_a_standard_eighty_by_twenty_four_terminal(self):
        static = station_information(self.context)
        dynamic = dynamic_status(STATUS, connected=True, zoom_camera=3, latest_notice="--",
                                 latest_warning="--", acquire_hint="press Enter to acquire",
                                 extra_rows=self.rows)
        self.assertEqual(len(static) + 1 + len(dynamic), 24)
        self.assertLessEqual(max(map(len, static + station_compact(self.context) + dynamic)), 79)
        self.assertTrue(dynamic[-5].startswith("LRF") and dynamic[-4].startswith("STATION")
                        and dynamic[-3].startswith("CLIENT"))
        self.assertIn("next: press Enter to acquire", "\n".join(dynamic))

    def test_display_renders_station_reference_and_rows(self):
        output = _Output(True)
        display = TerminalDisplay("127.0.0.1:5800", refresh_hz=5, non_tty_interval_s=10,
                                  stream=output, size_provider=lambda: (80, 24),
                                  information=station_information, compact=station_compact,
                                  acquire_hint="press Enter to acquire")
        display.update(STATUS, connected=True, zoom_camera=1, extra_rows=self.rows)
        text = output.getvalue()
        self.assertIn("OPERATOR STATION", text)
        self.assertIn("Enter acquire", text)
        self.assertIn("STATION", text)
        self.assertIn("EOM2 0", text)
        display.close()

    def test_plain_output_carries_the_station_rows(self):
        output = _Output(False)
        display = TerminalDisplay("127.0.0.1:5800", refresh_hz=5, non_tty_interval_s=10,
                                  stream=output, title="EO operator station")
        display.update(STATUS, connected=True, zoom_camera=1, extra_rows=self.rows)
        text = output.getvalue()
        self.assertIn("EO operator station started", text)
        self.assertIn("STATION  cam", text)


class LauncherTests(unittest.TestCase):
    def run_launcher(self, *args):
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV")}
        return subprocess.run([sys.executable, str(ROOT / "scripts/run_operator_station.py"), *args],
                              cwd=tempfile.gettempdir(), env=env, stdin=subprocess.DEVNULL,
                              capture_output=True, text=True)

    def test_interactive_run_refuses_piped_stdin_before_any_output(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "run"
            result = self.run_launcher("--output", str(target))
            self.assertEqual(result.returncode, 2)
            self.assertIn("interactive terminal", result.stderr)
            self.assertFalse(target.exists())

    def test_headless_seconds_must_be_finite_and_nonnegative(self):
        for value in ("-1", "nan", "inf"):
            with self.subTest(value=value):
                result = self.run_launcher("--headless-seconds", value)
                self.assertEqual(result.returncode, 2)
                self.assertIn("finite and nonnegative", result.stderr)

    @unittest.skipIf(importlib.util.find_spec("cv2") is None, "Optional tracker extra is not installed")
    def test_headless_preflight_needs_no_display(self):
        config = ROOT / "example_apps/tracker/config/tracker.yaml"
        without_display = {k: v for k, v in os.environ.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY")}
        with patch.object(preflight, "require_native"), patch.object(preflight, "require_free_endpoints"), \
                patch.object(preflight.host, "requires_display_environment", return_value=True), \
                patch.dict(os.environ, without_display, clear=True):
            preflight.check_station(ROOT, config, headless=True)
            with self.assertRaisesRegex(ValueError, "graphics display"):
                preflight.check_station(ROOT, config, headless=False)


try:
    import cv2
except ModuleNotFoundError:
    cv2 = None


@unittest.skipIf(cv2 is None, "Optional tracker extra is not installed")
class SymbologyTests(unittest.TestCase):
    def render(self, **overrides):
        import numpy as np
        from operator_station.symbology import render
        values = dict(
            image=np.zeros((CONFIG.height_px, CONFIG.width_px, 3), np.uint8),
            width=CONFIG.width_px, height=CONFIG.height_px, camera=2, algorithm="csrt",
            box_size=96, acquisition=acquisition_box(CONFIG.width_px, CONFIG.height_px, 96),
            track_box=None, track_state="IDLE", gyro_enabled=True,
            status={"mode": "MANUAL", "offset_px": [0.0, 0.0]}, connected=True)
        values.update(overrides)
        return render(**values)

    def test_frame_is_not_modified_and_keeps_its_size(self):
        import numpy as np
        image = np.zeros((CONFIG.height_px, CONFIG.width_px, 3), np.uint8)
        view = self.render(image=image)
        self.assertEqual(view.shape, image.shape)
        self.assertEqual(int(image.sum()), 0)
        self.assertEqual(self.render(image=None).shape, image.shape)

    def test_track_box_and_aim_point_are_drawn_where_they_belong(self):
        from operator_station.symbology import AIM, TRACK
        view = self.render(track_box=(100.0, 300.0, 60.0, 60.0), track_state="TRACKING")
        self.assertEqual(tuple(int(v) for v in view[330, 100]), TRACK)  # left edge of the box
        import numpy as np

        def aim_pixels(view):
            return np.argwhere(np.all(view == np.array(AIM, np.uint8), axis=2))

        self.assertEqual(len(aim_pixels(self.render())), 0)  # zero offset: no aim marker
        cx, cy = CONFIG.width_px // 2, CONFIG.height_px // 2
        view = self.render(status={"mode": "TRACKER", "offset_px": [80.0, 60.0]})
        # The diamond outline is drawn around boresight + offset (image x right, y down).
        rows, columns = aim_pixels(view).T
        self.assertLessEqual(abs(int(np.median(columns)) - (cx + 80)), 8)
        self.assertLessEqual(abs(int(np.median(rows)) - (cy + 60)), 8)


    def test_laser_mark_and_warning_are_drawn(self):
        import numpy as np
        from operator_station.laser import LaserMark
        from operator_station.symbology import LASER

        def pixels(view, colour, rows=slice(None), cols=slice(None)):
            return np.argwhere(np.all(view[rows, cols] == np.array(colour, np.uint8), axis=2))

        view = self.render(laser=LaserMark(400.0, 300.0, "hit", 152.3))
        found = pixels(view, LASER, slice(280, 320), slice(380, 420))
        self.assertGreater(len(found), 20)                          # ringed cross at (400, 300)
        self.assertEqual(len(pixels(self.render(), LASER)), 0)
        # The thin hollow ring is anti-aliased: compare with the same frame without it.
        base = self.render()[230:282, 280:360].astype(int)
        hollow = self.render(laser=LaserMark(320.0, 256.0, "no_return", None))[230:282, 280:360].astype(int)
        self.assertGreater(int((np.abs(hollow - base).sum(axis=2) > 30).sum()), 20)
        warned = self.render(laser_warning="laser off target")[40:70].astype(int)
        reddish = (warned[:, :, 2] > 150) & (warned[:, :, 2] > warned[:, :, 1] + 80)
        self.assertGreater(int(reddish.sum()), 20)                  # red banner under the top strip

if __name__ == "__main__":
    unittest.main()
