'Unit tests for the EO Ethernet/RTP integration layer.'

from __future__ import annotations

import math
import socket
import sys
import threading
import time
import unittest
from dataclasses import dataclass
from types import SimpleNamespace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

import yaml  # noqa: E402

from eo_acquisition.config_loader import load_acquisition_config  # noqa: E402
from eo_acquisition.diagnostics import DiagnosticLog  # noqa: E402
from eo_acquisition.samples import (  # noqa: E402
    PIXEL_FORMAT_BGRA8,
    PIXEL_FORMAT_GRAY8,
    ImuSample,
    LrfSample,
    PanTiltState,
    Provenance,
    SampleMeta,
)
from eo_gimbal_control.commands import (  # noqa: E402
    CenterCommand,
    FovCommand,
    MovementCommand,
    StopCommand,
)
from eo_network import protocol, wire  # noqa: E402
from eo_network.backends import (  # noqa: E402
    BackendError,
    BackendUnsupported,
    TransportStats,
    VideoStreamConfig,
    build_backend,
)
from eo_network.backends.pure_python import PurePythonBackend  # noqa: E402
from eo_network.command_source import (  # noqa: E402
    NetworkCommandSource,
    encode_command_datagram,
)
from eo_network.config import (  # noqa: E402
    NetworkConfigError, build_network_config, port_table, telemetry_entries)
from eo_runtime.host import bridge_library_filename, default_bridge_library_path  # noqa: E402
from eo_network.rtp_clock import (  # noqa: E402
    RTP_TIMESTAMP_MODULUS,
    RtpClock,
    RtpClockError,
    sim_time_ns,
    unwrap,
)
from eo_network.senders import (  # noqa: E402
    ActiveFovRegistry,
    GimbalStateSender,
    TelemetrySender,
    VideoStreamSender,
    verify_enum_coverage,
)

BRIDGE_PATH = default_bridge_library_path(ROOT)  # .so / .dll / .dylib for this OS
BRIDGE_REASON = (
    f"{BRIDGE_PATH} not built; run python scripts/build.py to exercise the "
    f"native udp_rtp backend"
)


def meta(stream: str, seq: int, sim_time_s: float) -> SampleMeta:
    return SampleMeta(stream, seq, sim_time_s, Provenance.NATIVE)


# ---------------------------------------------------------------------------
# RTP clock
# ---------------------------------------------------------------------------
class RtpClockTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = RtpClock(90000)

    def test_baseline_grids_are_exact(self) -> None:
        # The whole no-drift claim rests on these being integers.
        self.assertEqual(self.clock.assert_exact_grid(8, "step"), 720)
        self.assertEqual(self.clock.assert_exact_grid(40, "camera"), 3600)
        # The documented opt-in high-rate profile must also be exact, so that
        # switching to it cannot silently introduce sub-tick drift.
        self.assertEqual(self.clock.assert_exact_grid(4, "future step"), 360)
        self.assertEqual(self.clock.assert_exact_grid(20, "future camera"), 1800)

    def test_non_dividing_clock_rate_is_refused(self) -> None:
        # 8 ms at 44100 Hz is 352.8 ticks. Accepting it would accumulate a
        # systematic error invisible per sample and obvious after minutes.
        with self.assertRaises(RtpClockError) as raised:
            RtpClock(44100).assert_exact_grid(8, "step")
        self.assertIn("not a whole number", str(raised.exception))

    def test_ticks_accumulate_without_drift_over_a_long_run(self) -> None:
        # One hour of 8 ms steps. Computing each independently from simulation
        # time must agree exactly with the ideal grid at every step.
        for step in range(0, 450_000, 997):        # a prime stride, ~450 samples
            sim_s = step * 0.008
            self.assertEqual(self.clock.ticks_for_seconds(sim_s),
                             (step * 720) % RTP_TIMESTAMP_MODULUS)

    def test_seconds_and_nanoseconds_paths_agree(self) -> None:
        for sim_s in (0.0, 0.008, 0.04, 1.234567, 987.654321):
            self.assertEqual(self.clock.ticks_for_seconds(sim_s),
                             self.clock.ticks_for_ns(sim_time_ns(sim_s)))

    def test_timestamp_wraps_modulo_2_32(self) -> None:
        wrap_s = RTP_TIMESTAMP_MODULUS / 90000.0
        self.assertLess(self.clock.ticks_for_seconds(wrap_s + 1.0), RTP_TIMESTAMP_MODULUS)
        self.assertEqual(self.clock.ticks_for_seconds(wrap_s + 1.0), 90000)

    def test_unwrap_reconstructs_a_monotonic_counter(self) -> None:
        ticks = [(k * 3600) % RTP_TIMESTAMP_MODULUS
                 for k in range(1_193_040, 1_193_060)]      # spans the wrap
        unwrapped = [ticks[0]]
        for value in ticks[1:]:
            unwrapped.append(unwrap(unwrapped[-1], value))
        self.assertTrue(all(b - a == 3600 for a, b in zip(unwrapped, unwrapped[1:])),
                        "unwrapped timestamps must advance by exactly one frame interval")

    def test_epoch_offset_shifts_the_stream(self) -> None:
        offset = RtpClock(90000, epoch_offset_ticks=12345)
        self.assertEqual(offset.ticks_for_seconds(0.0), 12345)
        self.assertEqual(offset.ticks_for_seconds(1.0), 12345 + 90000)

    def test_negative_and_out_of_range_values_are_refused(self) -> None:
        with self.assertRaises(RtpClockError):
            self.clock.ticks_for_seconds(-0.001)
        with self.assertRaises(RtpClockError):
            RtpClock(0)
        with self.assertRaises(RtpClockError):
            RtpClock(90000, epoch_offset_ticks=RTP_TIMESTAMP_MODULUS)


# ---------------------------------------------------------------------------
# EOT1 wire schema
# ---------------------------------------------------------------------------
class WireSchemaTests(unittest.TestCase):
    def test_header_round_trips(self) -> None:
        datagram = wire.encode(wire.MessageType.LRF_RANGE, 7, 8_000_000, 720,
                               wire.encode_lrf(123.5, True))
        header, payload = wire.decode(datagram)
        self.assertEqual(header.message_type, wire.MessageType.LRF_RANGE)
        self.assertEqual((header.seq, header.sim_time_ns, header.rtp_timestamp),
                         (7, 8_000_000, 720))
        self.assertEqual(wire.decode_lrf(payload),
                         {"range_m": 123.5, "in_configured_range": True})

    def test_every_payload_round_trips(self) -> None:
        cases = [
            (wire.MessageType.PAYLOAD_IMU,
             wire.encode_imu((0.1, -0.2, 3.0), (1.5, -2.5, 0.0), (0.0, 0.0, -9.81)),
             wire.decode_imu),
            (wire.MessageType.PAN_TILT_STATE, wire.encode_pan_tilt(-1.25, 0.75),
             wire.decode_pan_tilt),
            (wire.MessageType.CAMERA_METADATA,
             wire.encode_camera_metadata(3, wire.PIXEL_CODE_YUYV422_MONO, 640, 512,
                                         math.radians(8.0), 0x0E051003, 96),
             wire.decode_camera_metadata),
        ]
        for message_type, payload, decoder in cases:
            with self.subTest(message_type=message_type):
                header, body = wire.decode(
                    wire.encode(message_type, 1, 0, 0, payload))
                self.assertEqual(header.message_type, message_type)
                self.assertEqual(decoder(body), decoder(payload))

    def test_camera_metadata_preserves_identity_and_fov(self) -> None:
        # The GUI checkpoints turn on this: metadata must say which camera and
        # what zoom, or a mislabelled stream is undetectable.
        decoded = wire.decode_camera_metadata(wire.encode_camera_metadata(
            2, wire.PIXEL_CODE_YUYV422_MONO, 640, 512, math.radians(30.0),
            0x0E051002, 96))
        self.assertEqual(decoded["camera_id"], 2)
        self.assertAlmostEqual(math.degrees(decoded["active_fov_rad"]), 30.0, places=9)
        self.assertEqual(decoded["ssrc"], 0x0E051002)

    def test_gimbal_state_optionals_survive_as_none(self) -> None:
        payload = wire.encode_gimbal_state(
            0.1, 0.2, 0.3, 0.4, None, None, None, 1.0, 0.5, 0.1, 1, 2, 3, None, 10, 4)
        decoded = wire.decode_gimbal_state(payload)
        self.assertIsNone(decoded["pan_rate_meas_rad_s"])
        self.assertIsNone(decoded["tilt_rate_meas_rad_s"])
        self.assertIsNone(decoded["command_age_s"])
        self.assertIsNone(decoded["last_accepted_seq"])
        self.assertEqual(decoded["accepted_commands"], 10)

    def test_gimbal_state_present_optionals_are_distinguishable_from_zero(self) -> None:
        # A measured rate of exactly 0.0 must not read as "not measured".
        decoded = wire.decode_gimbal_state(wire.encode_gimbal_state(
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.5, 0.1, 0, 0, 0, 0, 0, 0))
        self.assertEqual(decoded["pan_rate_meas_rad_s"], 0.0)
        self.assertEqual(decoded["command_age_s"], 0.0)
        self.assertEqual(decoded["last_accepted_seq"], 0)

    def test_malformed_datagrams_are_refused_by_class(self) -> None:
        good = wire.encode(wire.MessageType.COMMAND, 1, 0, 0,
                           wire.encode_command(wire.CommandKind.STOP))
        cases = {
            "short_datagram": b"EOT1\x01",
            "bad_magic": b"XXXX" + good[4:],
            "bad_version": good[:4] + b"\x09" + good[5:],
            "unknown_message_type": good[:5] + b"\x7e" + good[6:],
            "length_mismatch": good + b"trailing",
            "bad_crc": bytes(b ^ 0xFF if i == 40 else b for i, b in enumerate(good)),
        }
        for reason, datagram in cases.items():
            with self.subTest(reason=reason):
                with self.assertRaises(wire.WireError) as raised:
                    wire.decode(datagram)
                self.assertEqual(raised.exception.reason, reason)

    def test_truncation_is_caught_even_with_a_valid_prefix(self) -> None:
        good = wire.encode(wire.MessageType.PAYLOAD_IMU, 1, 0, 0,
                           wire.encode_imu((0,) * 3, (0,) * 3, (0,) * 3))
        with self.assertRaises(wire.WireError) as raised:
            wire.decode(good[:-8])
        self.assertEqual(raised.exception.reason, "length_mismatch")

    def test_crc_check_can_be_disabled_but_length_still_holds(self) -> None:
        good = wire.encode(wire.MessageType.LRF_RANGE, 1, 0, 0, wire.encode_lrf(1.0, True))
        corrupted = bytes(b ^ 0xFF if i == 35 else b for i, b in enumerate(good))
        wire.decode(corrupted, verify_crc=False)          # tolerated
        with self.assertRaises(wire.WireError):
            wire.decode(corrupted[:-1], verify_crc=False)  # framing still enforced

    def test_command_decode_does_not_judge_values(self) -> None:
        # Semantic invalidity must reach the safety layer and be counted there,
        # rather than being swallowed by the wire decoder.
        decoded = wire.decode_command(
            wire.encode_command(wire.CommandKind.MOVE, pan_rate_rad_s=float("nan")))
        self.assertTrue(math.isnan(decoded["pan_rate_rad_s"]))

    def test_unknown_command_opcode_is_refused(self) -> None:
        with self.assertRaises(wire.WireError) as raised:
            wire.decode_command(b"\x7f\x00\x00\x00" + bytes(24))
        self.assertEqual(raised.exception.reason, "unknown_command_kind")

    def test_declared_payload_sizes_match_the_encoders(self) -> None:
        self.assertEqual(len(wire.encode_imu((0,) * 3, (0,) * 3, (0,) * 3)),
                         wire.PAYLOAD_BYTES[wire.MessageType.PAYLOAD_IMU])
        self.assertEqual(len(wire.encode_command(wire.CommandKind.STOP)),
                         wire.PAYLOAD_BYTES[wire.MessageType.COMMAND])


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
def load_document() -> dict:
    return yaml.safe_load((ROOT / "config" / "network.yaml").read_text(encoding="utf-8"))


class NetworkConfigTests(unittest.TestCase):
    def test_diagnostic_settings_are_configuration_owned(self) -> None:
        document = load_document()
        document["network"]["diagnostics"] = {
            "capacity": 1234,
            "echo": True,
            "stats_interval_s": 2.5,
        }
        config = build_network_config(document)
        self.assertEqual(config.diagnostics_capacity, 1234)
        self.assertTrue(config.diagnostics_echo)
        self.assertEqual(config.stats_interval_s, 2.5)

    def test_repository_configuration_is_valid(self) -> None:
        config = build_network_config(load_document())
        self.assertEqual(len(config.video), 3)
        self.assertEqual(config.video["cam1"].camera_id, 1)
        self.assertEqual(config.video["cam3"].camera_id, 3)
        self.assertIn("gimbal_state", config.telemetry)
        # Every stream is on except the debug truth stream (run_example.py --truth-stream).
        self.assertEqual(config.telemetry_enabled, frozenset(config.telemetry) - {"scene_truth"})
        self.assertTrue(all(settings.metadata_enabled for settings in config.video.values()))

    def test_non_video_streams_can_be_disabled_without_losing_their_endpoint(self) -> None:
        document = load_document()
        document["network"]["outbound"]["telemetry"]["tower"]["lrf_range"]["enabled"] = False
        document["network"]["outbound"]["video_metadata"]["cam3"]["enabled"] = False
        config = build_network_config(document)
        self.assertIn("lrf_range", config.telemetry)
        self.assertNotIn("lrf_range", config.telemetry_enabled)
        self.assertFalse(config.video["cam3"].metadata_enabled)

    def test_stream_enabled_must_be_boolean(self) -> None:
        document = load_document()
        document["network"]["outbound"]["telemetry"]["tower"]["lrf_range"]["enabled"] = "yes"
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("enabled", str(raised.exception))

    def test_required_camera_video_cannot_be_disabled(self) -> None:
        document = load_document()
        document["network"]["outbound"]["video"]["cam1"]["enabled"] = False
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("Every carried camera streams", str(raised.exception))

    def test_every_stream_has_a_distinct_port(self) -> None:
        config = build_network_config(load_document())
        ports = [settings.endpoint.port for settings in config.video.values()]
        ports += [settings.metadata_endpoint.port for settings in config.video.values()]
        ports += [endpoint.port for endpoint in config.telemetry.values()]
        self.assertEqual(len(ports), len(set(ports)),
                         "streams are independent and must not share a port")

    def test_duplicate_ports_are_refused(self) -> None:
        document = load_document()
        video = document["network"]["outbound"]["video"]
        video["cam2"]["port"] = video["cam1"]["port"]
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("assigned to both", str(raised.exception))

    def test_a_missing_camera_is_refused(self) -> None:
        document = load_document()
        del document["network"]["outbound"]["video"]["cam3"]
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("cam3", str(raised.exception))

    def test_a_missing_telemetry_stream_is_refused(self) -> None:
        document = load_document()
        del document["network"]["outbound"]["telemetry"]["tower"]["gimbal_state"]
        with self.assertRaisesRegex(NetworkConfigError, "telemetry.tower.gimbal_state"):
            build_network_config(document)

    def test_telemetry_streams_belong_to_their_section(self) -> None:
        document = load_document()
        telemetry = document["network"]["outbound"]["telemetry"]
        telemetry["tower"]["vehicle_imu"] = telemetry["vehicle"].pop("vehicle_imu")
        with self.assertRaisesRegex(NetworkConfigError, "tower.vehicle_imu: not a tower stream"):
            build_network_config(document)
        document = load_document()
        telemetry = document["network"]["outbound"]["telemetry"]
        telemetry["vehicle"]["payload_imu"] = telemetry["tower"].pop("payload_imu")
        with self.assertRaisesRegex(NetworkConfigError, "vehicle.payload_imu: not a vehicle stream"):
            build_network_config(document)
        document = load_document()          # a custom protocol's extra channel is a vehicle entry
        document["network"]["outbound"]["telemetry"]["vehicle"]["my_channel"] = {"port": 5790}
        self.assertEqual(list(build_network_config(document).telemetry)[-1], "my_channel")
        document = load_document()
        document["network"]["outbound"]["telemetry"]["payload_imu"] = {"port": 5710}
        with self.assertRaisesRegex(NetworkConfigError, "exactly the sections"):
            build_network_config(document)

    def test_telemetry_keeps_the_canonical_order(self) -> None:
        config = build_network_config(load_document())
        self.assertEqual(list(config.telemetry), [
            "payload_imu", "vehicle_imu", "lrf_range", "pan_tilt_state", "gimbal_state",
            "sensor_geometry", "scene_truth"])
        self.assertEqual(list(telemetry_entries(load_document()["network"])), list(config.telemetry))

    def test_only_carried_cameras_stream(self) -> None:
        cameras = {name: SimpleNamespace(width_px=640, height_px=512, sampling_period_ms=40,
                                         output="rgb")
                   for name in ("cam1", "cam3")}
        config = build_network_config(load_document(), cameras)
        self.assertEqual({name: s.camera_id for name, s in config.video.items()}, {"cam1": 1, "cam3": 3})
        document = load_document()
        document["network"]["outbound"]["video"]["cam2"]["enabled"] = False  # not carried
        self.assertEqual(list(build_network_config(document, cameras).video), ["cam1", "cam3"])

    def test_port_block_zero_keeps_todays_ports(self) -> None:
        config = build_network_config(load_document())
        (ports,) = port_table(config, (0,), 5800).values()
        self.assertEqual({name: e.port for name, e in ports.telemetry.items()},
                         {"payload_imu": 5710, "lrf_range": 5712, "pan_tilt_state": 5713,
                          "gimbal_state": 5714})
        self.assertEqual((ports.command_port, ports.operator_port), (5820, 5800))

    def test_later_port_blocks_shift_only_tower_ports(self) -> None:
        config = build_network_config(load_document())
        table = port_table(config, (0, 1), 5800)
        self.assertEqual(table[1].telemetry["gimbal_state"].port, 6714)
        self.assertEqual((table[1].command_port, table[1].operator_port), (6820, 6800))
        self.assertEqual(config.video["cam1"].endpoint.port, 5600)  # cameras never shift

    def test_port_collisions_across_blocks_are_refused(self) -> None:
        document = load_document()
        document["network"]["port_block_step"] = 5           # block 1 payload_imu = 5715 = geometry
        config = build_network_config(document)
        with self.assertRaisesRegex(NetworkConfigError, "port 5715 is assigned to both"):
            port_table(config, (0, 1), 5800)
        config = build_network_config(load_document())
        with self.assertRaisesRegex(NetworkConfigError, "port 5600 is assigned to both"):
            port_table(config, (0,), 5600)                   # OP1 on a video port
        with self.assertRaisesRegex(NetworkConfigError, "port 5820 is assigned to both"):
            port_table(config, (0,), 5820)                   # OP1 on the tracker channel
        with self.assertRaisesRegex(NetworkConfigError, "outside the usable range"):
            port_table(config, (0, 60), 5800)

    def test_static_payload_type_must_be_refused(self) -> None:
        document = load_document()
        document["network"]["rtp"]["payload_type"] = 26     # RFC 3551 static JPEG
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("96..127", str(raised.exception))

    def test_shared_ssrc_is_refused(self) -> None:
        document = load_document()
        document["network"]["rtp"]["ssrc"]["cam2"] =\
            document["network"]["rtp"]["ssrc"]["cam1"]
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("distinct", str(raised.exception))

    def test_undersized_mtu_is_refused(self) -> None:
        document = load_document()
        document["network"]["transport"]["path_mtu_bytes"] = 300
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(document)
        self.assertIn("576", str(raised.exception))

    def test_privileged_port_is_refused(self) -> None:
        document = load_document()
        document["network"]["outbound"]["video"]["cam1"]["port"] = 80
        with self.assertRaises(NetworkConfigError):
            build_network_config(document)

    def test_odd_camera_width_is_refused(self) -> None:
        @dataclass
        class FakeCamera:
            width_px: int
            height_px: int
            sampling_period_ms: int
            output: str = "rgb"

        cameras = {"cam1": FakeCamera(641, 512, 40),
                   "cam2": FakeCamera(640, 512, 40),
                   "cam3": FakeCamera(640, 512, 40)}
        with self.assertRaises(NetworkConfigError) as raised:
            build_network_config(load_document(), cameras)
        self.assertIn("pgroup", str(raised.exception))

    def test_frame_rate_follows_the_configured_sampling_period(self) -> None:
        @dataclass
        class FakeCamera:
            width_px: int
            height_px: int
            sampling_period_ms: int
            output: str = "rgb"

        cameras = {name: FakeCamera(640, 512, 20) for name in
                   ("cam1", "cam2", "cam3")}
        config = build_network_config(load_document(), cameras)
        # 20 ms sampling is 50 fps, and the wire must say so rather than 25.
        self.assertEqual((config.video["cam1"].fps_numerator,
                          config.video["cam1"].fps_denominator), (1000, 20))

    def test_unknown_backend_names_the_legal_ones(self) -> None:
        with self.assertRaises(BackendError) as raised:
            build_backend("smoke_signals")
        self.assertIn("udp_rtp", str(raised.exception))
        self.assertIn("pure_python", str(raised.exception))


# ---------------------------------------------------------------------------
# Backends
# ---------------------------------------------------------------------------
class PurePythonBackendTests(unittest.TestCase):
    def setUp(self) -> None:
        self.backend = PurePythonBackend()
        self.addCleanup(self.backend.close)

    def test_datagram_round_trip(self) -> None:
        receiver = self.backend.open_datagram_receiver("127.0.0.1", 45510, 500)
        sender = self.backend.open_datagram_sender("127.0.0.1", 45510)
        sender.send(b"hello")
        self.assertEqual(receiver.receive(), b"hello")
        self.assertEqual(sender.stats().packets, 1)

    def test_idle_receive_returns_none_rather_than_raising(self) -> None:
        receiver = self.backend.open_datagram_receiver("127.0.0.1", 45511, 50)
        self.assertIsNone(receiver.receive())

    def test_sending_with_no_receiver_listening_succeeds(self) -> None:
        # A sensor stream must not stop because the tracker has not started.
        sender = self.backend.open_datagram_sender("127.0.0.1", 45512)
        sender.send(b"nobody is listening")
        self.assertEqual(sender.stats().errors, 0)

    def test_video_is_refused_loudly_not_approximated(self) -> None:
        with self.assertRaises(BackendUnsupported) as raised:
            self.backend.open_video_sender(
                VideoStreamConfig("127.0.0.1", 45513, 640, 512, 25, 1, 90000, 96, 1))
        self.assertIn("udp_rtp", str(raised.exception))

    def test_oversized_datagram_is_refused(self) -> None:
        sender = self.backend.open_datagram_sender("127.0.0.1", 45514)
        with self.assertRaises(BackendError):
            sender.send(bytes(70000))


@unittest.skipUnless(BRIDGE_PATH.exists(), BRIDGE_REASON)
class NativeBackendTests(unittest.TestCase):
    def setUp(self) -> None:
        self.backend = build_backend("udp_rtp", {
            "library_path": str(BRIDGE_PATH), "path_mtu_bytes": 1500,
            "send_buffer_bytes": 1 << 22, "receive_buffer_bytes": 1 << 20,
            "max_datagram_bytes": 2048,
        })
        self.addCleanup(self.backend.close)

    def test_sdp_declares_the_stream_geometry(self) -> None:
        sender = self.backend.open_video_sender(
            VideoStreamConfig("127.0.0.1", 45520, 640, 512, 25, 1, 90000, 96, 0x0E051001))
        sdp = sender.sdp()
        self.assertIn("width=640", sdp)
        self.assertIn("height=512", sdp)
        self.assertIn("sampling=YCbCr-4:2:2", sdp)
        self.assertIn("a=rtpmap:96 raw/90000", sdp)

    def test_frame_send_counts_packets_and_bytes(self) -> None:
        sender = self.backend.open_video_sender(
            VideoStreamConfig("127.0.0.1", 45521, 64, 8, 25, 1, 90000, 96, 1))
        sender.send_frame(bytes(64 * 8 * 4), "bgra8_color", 3600)
        stats = sender.stats()
        self.assertEqual(stats.frames, 1)
        self.assertGreater(stats.packets, 0)
        self.assertEqual(stats.errors, 0)

    def test_wrong_frame_size_is_refused_with_context(self) -> None:
        sender = self.backend.open_video_sender(
            VideoStreamConfig("127.0.0.1", 45522, 64, 8, 25, 1, 90000, 96, 1))
        with self.assertRaises(BackendError) as raised:
            sender.send_frame(bytes(10), "bgra8_color", 0)
        self.assertIn("expected", str(raised.exception))

    def test_a_missing_library_is_reported_actionably(self) -> None:
        missing = "build/does_not_exist" + Path(bridge_library_filename()).suffix
        with self.assertRaises(BackendError) as raised:
            build_backend("udp_rtp", {"library_path": missing})
        self.assertIn("scripts/build.py", str(raised.exception))

    def test_another_platforms_library_format_is_refused_with_the_expected_name(self) -> None:
        foreign = ".so" if Path(bridge_library_filename()).suffix != ".so" else ".dll"
        with self.assertRaises(BackendError) as raised:
            build_backend("udp_rtp", {"library_path": "build/eo_net_bridge/libeo_net_bridge" + foreign})
        self.assertIn(bridge_library_filename(), str(raised.exception))


# ---------------------------------------------------------------------------
# Outbound adapters
# ---------------------------------------------------------------------------
class RecordingDatagramSender:
    """Captures datagrams instead of sending them."""

    def __init__(self) -> None:
        self.datagrams: list[bytes] = []
        self.closed = False

    def send(self, data: bytes) -> None:
        self.datagrams.append(data)

    def stats(self) -> TransportStats:
        return TransportStats(packets=len(self.datagrams))

    def close(self) -> None:
        self.closed = True


class RecordingVideoSender:
    def __init__(self) -> None:
        self.frames: list[tuple[int, str, int]] = []
        self.closed = False
        self.fail_next = False

    def send_frame(self, data: bytes, source_format: str, rtp_timestamp: int) -> None:
        if self.fail_next:
            self.fail_next = False
            raise BackendError("simulated transport failure")
        self.frames.append((len(data), source_format, rtp_timestamp))

    def sdp(self) -> str:
        return "v=0"

    def stats(self) -> TransportStats:
        return TransportStats(frames=len(self.frames))

    def close(self) -> None:
        self.closed = True


@dataclass(frozen=True)
class FakeFrame:
    meta: SampleMeta
    width_px: int
    height_px: int
    data: bytes
    pixel_format: str


class VideoSenderTests(unittest.TestCase):
    def setUp(self) -> None:
        self.config = build_network_config(load_document(), load_acquisition_config(ROOT).cameras)
        self.settings = self.config.video["cam2"]
        self.video = RecordingVideoSender()
        self.metadata = RecordingDatagramSender()
        self.fov = ActiveFovRegistry({"cam1": math.radians(70.0),
                                      "cam2": math.radians(40.0),
                                      "cam3": math.radians(8.0)})
        self.sender = VideoStreamSender(
            self.settings, self.video, self.metadata, self.config.clock,
            self.config.payload_type, self.fov, DiagnosticLog("test"))

    def frame(self, seq: int, sim_time_s: float, pixel_format: str = PIXEL_FORMAT_BGRA8):
        per_pixel = 4 if pixel_format == PIXEL_FORMAT_BGRA8 else 1
        return FakeFrame(meta("cam2", seq, sim_time_s), 640, 512,
                         bytes(640 * 512 * per_pixel), pixel_format)

    def test_rtp_timestamp_comes_from_simulation_time(self) -> None:
        self.sender.consume(self.frame(1, 0.040))
        self.sender.consume(self.frame(2, 0.080))
        self.assertEqual([entry[2] for entry in self.video.frames], [3600, 7200])

    def test_a_dropped_frame_leaves_a_timestamp_gap_not_a_shifted_clock(self) -> None:
        # seq 2 never arrives; seq 3's timestamp must still be its own sim time.
        self.sender.consume(self.frame(1, 0.040))
        self.sender.consume(self.frame(3, 0.120))
        self.assertEqual([entry[2] for entry in self.video.frames], [3600, 10800])

    def test_bgra_mono_camera_uses_the_mono_conversion(self) -> None:
        self.sender.consume(self.frame(1, 0.04))
        self.assertEqual(self.video.frames[0][1], "bgra8_mono")

    def test_source_format_follows_the_sample_not_the_configuration(self) -> None:
        # An already-converted GRAY8 frame must not be run through the BGRA
        # converter, which would produce byte-correct visual garbage.
        self.sender.consume(self.frame(1, 0.04, PIXEL_FORMAT_GRAY8))
        self.assertEqual(self.video.frames[0][1], "gray8")

    def test_colour_camera_uses_the_colour_conversion(self) -> None:
        sender = VideoStreamSender(
            self.config.video["cam1"], RecordingVideoSender(),
            RecordingDatagramSender(), self.config.clock, self.config.payload_type,
            self.fov, DiagnosticLog("test"))
        sender.consume(FakeFrame(meta("cam1", 1, 0.04), 640, 512,
                                 bytes(640 * 512 * 4), PIXEL_FORMAT_BGRA8))
        self.assertEqual(sender.video.frames[0][1], "bgra8_color")

    def test_metadata_accompanies_every_frame_and_shares_its_timestamp(self) -> None:
        self.sender.consume(self.frame(11, 0.040))
        self.assertEqual(len(self.metadata.datagrams), 1)
        header, payload = wire.decode(self.metadata.datagrams[0])
        self.assertEqual(header.message_type, wire.MessageType.CAMERA_METADATA)
        self.assertEqual(header.seq, 11, "the internal sample seq is preserved verbatim")
        self.assertEqual(header.rtp_timestamp, self.video.frames[0][2],
                         "metadata joins its frame by rtp_timestamp")
        decoded = wire.decode_camera_metadata(payload)
        self.assertEqual(decoded["camera_id"], 2)
        self.assertEqual(decoded["ssrc"], self.settings.ssrc)

    def test_metadata_reports_the_live_fov_not_a_configured_default(self) -> None:
        self.fov.set("cam2", math.radians(50.0))
        self.sender.consume(self.frame(1, 0.04))
        decoded = wire.decode_camera_metadata(wire.decode(self.metadata.datagrams[0])[1])
        self.assertAlmostEqual(math.degrees(decoded["active_fov_rad"]), 50.0, places=6)

    def test_a_video_failure_does_not_emit_orphan_metadata(self) -> None:
        # Metadata claiming a frame that was never sent would corrupt the join.
        self.video.fail_next = True
        with self.assertRaises(BackendError):
            self.sender.consume(self.frame(1, 0.04))
        self.assertEqual(self.metadata.datagrams, [])

    def test_disabled_metadata_sends_video_without_a_sidecar(self) -> None:
        sender = VideoStreamSender(
            self.settings, RecordingVideoSender(), None, self.config.clock,
            self.config.payload_type, self.fov, DiagnosticLog("test"))
        sender.consume(self.frame(1, 0.04))
        self.assertEqual(len(sender.video.frames), 1)
        self.assertEqual(sender.metadata_sent, 0)


class TelemetrySenderTests(unittest.TestCase):
    def setUp(self) -> None:
        self.config = build_network_config(load_document())
        self.sink = RecordingDatagramSender()

    def test_imu_sample_maps_onto_the_wire(self) -> None:
        sender = TelemetrySender("payload_imu", protocol.KIND_IMU, self.sink,
                                 self.config.clock, DiagnosticLog("test"))
        sender.consume(ImuSample(meta("payload_imu", 5, 0.008), (0.1, 0.2, 0.3),
                                 (1.0, 2.0, 3.0), (0.0, 0.0, -9.81)))
        header, payload = wire.decode(self.sink.datagrams[0])
        self.assertEqual(header.seq, 5)
        self.assertEqual(header.sim_time_ns, 8_000_000)
        self.assertEqual(header.rtp_timestamp, 720)
        self.assertEqual(wire.decode_imu(payload)["angular_rate_rad_s"], (1.0, 2.0, 3.0))

    def test_lrf_and_joint_state_map_onto_the_wire(self) -> None:
        lrf = TelemetrySender("lrf_range", protocol.KIND_LRF, self.sink,
                              self.config.clock, DiagnosticLog("test"))
        lrf.consume(LrfSample(meta("lrf_range", 1, 0.04), 87.25, True))
        joint = TelemetrySender("pan_tilt_state", protocol.KIND_ENCODER, self.sink,
                                self.config.clock, DiagnosticLog("test"))
        joint.consume(PanTiltState(meta("pan_tilt_state", 2, 0.008), -0.5, 0.25))
        self.assertEqual(wire.decode_lrf(wire.decode(self.sink.datagrams[0])[1])["range_m"],
                         87.25)
        self.assertEqual(wire.decode_pan_tilt(wire.decode(self.sink.datagrams[1])[1]),
                         {"pan_rad": -0.5, "tilt_rad": 0.25})

    def test_gimbal_state_enums_have_wire_codes(self) -> None:
        # Every domain enum needs an explicit wire code; otherwise it would encode
        # as 255 and be visible only in a packet capture.
        verify_enum_coverage()

    def test_gimbal_state_report_maps_onto_the_wire(self) -> None:
        from eo_gimbal_control.safety import GimbalStateReport, LimitState, SafetyState

        sender = GimbalStateSender(self.sink, self.config.clock, DiagnosticLog("test"))
        sender.consume(GimbalStateReport(
            sim_timestamp=1.0, pan_position_rad=0.5, tilt_position_rad=-0.25,
            pan_rate_cmd_rad_s=0.3, tilt_rate_cmd_rad_s=0.0,
            pan_rate_meas_rad_s=0.29, tilt_rate_meas_rad_s=None, command_age_s=0.016,
            pan_limit_state=LimitState.OK, tilt_limit_state=LimitState.APPROACH_MAX,
            safety_state=SafetyState.ACTIVE, active_fov_cam1_rad=math.radians(70.0),
            active_fov_cam2_rad=math.radians(40.0), active_fov_cam3_rad=math.radians(6.0),
            last_accepted_seq=99, accepted_commands=100, rejected_commands=3))
        header, payload = wire.decode(self.sink.datagrams[0])
        self.assertEqual(header.version, 2)
        decoded = wire.decode_gimbal_state(payload)
        self.assertAlmostEqual(decoded["pan_position_rad"], 0.5)
        self.assertAlmostEqual(decoded["active_fov_cam3_rad"], math.radians(6.0))
        self.assertIsNone(decoded["tilt_rate_meas_rad_s"])
        self.assertEqual(decoded["last_accepted_seq"], 99)
        self.assertEqual(decoded["safety_state"], 1)
        self.assertEqual(decoded["tilt_limit_state"], 3)

    def test_streams_are_independent(self) -> None:
        # Each sender owns its own socket and emits on its own data. Nothing
        # waits for another stream, and there is no master packet.
        first, second = RecordingDatagramSender(), RecordingDatagramSender()
        imu = TelemetrySender("payload_imu", protocol.KIND_IMU, first,
                              self.config.clock, DiagnosticLog("test"))
        lrf = TelemetrySender("lrf_range", protocol.KIND_LRF, second,
                              self.config.clock, DiagnosticLog("test"))
        for index in range(5):
            imu.consume(ImuSample(meta("payload_imu", index, index * 0.008),
                                  (0,) * 3, (0,) * 3, (0,) * 3))
        lrf.consume(LrfSample(meta("lrf_range", 0, 0.04), 1.0, True))
        self.assertEqual((len(first.datagrams), len(second.datagrams)), (5, 1))


# ---------------------------------------------------------------------------
# Inbound command path
# ---------------------------------------------------------------------------
class FakeReceiver:
    """Feeds queued datagrams to the command source, then blocks on timeouts."""

    def __init__(self, datagrams: list[bytes]) -> None:
        self._pending = list(datagrams)
        self._lock = threading.Lock()
        self.closed = False

    def push(self, datagram: bytes) -> None:
        with self._lock:
            self._pending.append(datagram)

    def receive(self) -> bytes | None:
        with self._lock:
            if self._pending:
                return self._pending.pop(0)
        time.sleep(0.002)
        return None

    def stats(self) -> TransportStats:
        return TransportStats()

    def close(self) -> None:
        self.closed = True


class CommandSourceTests(unittest.TestCase):
    def drain(self, source: NetworkCommandSource, now_s: float,
              expected: int, timeout_s: float = 2.0) -> list:
        deadline = time.monotonic() + timeout_s
        collected: list = []
        while len(collected) < expected and time.monotonic() < deadline:
            collected.extend(source.poll(now_s))
            time.sleep(0.005)
        return collected

    def test_every_opcode_maps_to_its_domain_command(self) -> None:
        datagrams = [
            encode_command_datagram(wire.CommandKind.MOVE, 1, pan_rate_rad_s=0.3,
                                    tilt_rate_rad_s=-0.1),
            encode_command_datagram(wire.CommandKind.STOP, 2),
            encode_command_datagram(wire.CommandKind.CENTER, 3),
            encode_command_datagram(wire.CommandKind.FOV, 4, camera_id=1,
                                    fov_rad=math.radians(60.0)),
        ]
        receiver = FakeReceiver(datagrams)
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        commands = self.drain(source, 1.5, 4)
        self.assertEqual([type(command) for command in commands],
                         [MovementCommand, StopCommand, CenterCommand, FovCommand])
        self.assertAlmostEqual(commands[0].pan_rate_rad_s, 0.3)
        self.assertAlmostEqual(commands[0].tilt_rate_rad_s, -0.1)
        self.assertEqual(commands[3].camera_id, 1)

    def test_sign_survives_the_network_mapping(self) -> None:
        # GUI checkpoint 4 depends on this: a sign flip here would move the
        # gimbal the wrong way while every counter looked correct.
        for pan, tilt in ((0.4, -0.2), (-0.4, 0.2)):
            with self.subTest(pan=pan):
                receiver = FakeReceiver([encode_command_datagram(
                    wire.CommandKind.MOVE, 1, pan_rate_rad_s=pan, tilt_rate_rad_s=tilt)])
                source = NetworkCommandSource(receiver, DiagnosticLog("test"))
                source.start()
                command = self.drain(source, 1.0, 1)[0]
                source.stop()
                self.assertEqual((command.pan_rate_rad_s, command.tilt_rate_rad_s),
                                 (pan, tilt))

    def test_timestamp_is_reception_time_not_the_senders_claim(self) -> None:
        # A sender claiming a far-future time must not produce a command that
        # looks fresher than it is (docs/reference/requirements.md §5.1).
        receiver = FakeReceiver([encode_command_datagram(
            wire.CommandKind.MOVE, 1, sim_time_ns=999_000_000_000, pan_rate_rad_s=0.1)])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        command = self.drain(source, 2.5, 1)[0]
        self.assertEqual(command.sim_timestamp, 2.5)

    def test_sender_sequence_is_honoured_verbatim(self) -> None:
        # A replayed seq must reach the safety layer so STALE_SEQ can refuse it.
        receiver = FakeReceiver([
            encode_command_datagram(wire.CommandKind.MOVE, 500, pan_rate_rad_s=0.1),
            encode_command_datagram(wire.CommandKind.MOVE, 7, pan_rate_rad_s=0.1),
        ])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        commands = self.drain(source, 1.0, 2)
        self.assertEqual([command.seq for command in commands], [500, 7])

    def test_out_of_range_values_reach_the_safety_layer(self) -> None:
        # The decoder preserves values so the safety layer can diagnose them.
        receiver = FakeReceiver([encode_command_datagram(
            wire.CommandKind.MOVE, 1, pan_rate_rad_s=float("nan"))])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        command = self.drain(source, 1.0, 1)[0]
        self.assertTrue(math.isnan(command.pan_rate_rad_s))
        self.assertEqual(source.stats.malformed, 0)

    def test_malformed_datagrams_are_refused_and_counted_by_reason(self) -> None:
        good = encode_command_datagram(wire.CommandKind.STOP, 1)
        receiver = FakeReceiver([
            b"EOT1\x01",                                          # short_datagram
            b"XXXX" + good[4:],                                   # bad_magic
            bytes(b ^ 0xFF if i == 40 else b for i, b in enumerate(good)),  # bad_crc
            wire.encode(wire.MessageType.LRF_RANGE, 1, 0, 0,
                        wire.encode_lrf(1.0, True)),              # wrong_message_type
            good,                                                 # the only good one
        ])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        commands = self.drain(source, 1.0, 1)
        self.assertEqual(len(commands), 1)
        self.assertEqual(source.stats.malformed, 4)
        self.assertEqual(
            set(source.stats.reasons),
            {"short_datagram", "bad_magic", "bad_crc", "wrong_message_type"})

    def test_a_flooding_sender_costs_bounded_memory(self) -> None:
        flood = [encode_command_datagram(wire.CommandKind.MOVE, seq, pan_rate_rad_s=0.1)
                 for seq in range(1000)]
        receiver = FakeReceiver(flood)
        source = NetworkCommandSource(receiver, DiagnosticLog("test"), queue_capacity=8)
        source.start()
        self.addCleanup(source.stop)
        deadline = time.monotonic() + 2.0
        while source.stats.datagrams < 1000 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertLessEqual(source.pending, 8)
        self.assertGreater(source.stats.dropped_overflow, 0)

    def test_drop_is_oldest_first_so_the_newest_command_survives(self) -> None:
        # Latest-valid-wins: after a flood, the freshest command must be present.
        receiver = FakeReceiver([])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"), queue_capacity=4)
        for seq in range(1, 21):
            source._admit(encode_command_datagram(
                wire.CommandKind.MOVE, seq, pan_rate_rad_s=float(seq)))
        commands = source.poll(1.0)
        self.assertEqual([command.seq for command in commands], [17, 18, 19, 20])

    def test_poll_is_bounded_per_step(self) -> None:
        receiver = FakeReceiver([])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"), queue_capacity=64,
                                      max_commands_per_step=4)
        for seq in range(1, 21):
            source._admit(encode_command_datagram(wire.CommandKind.MOVE, seq))
        self.assertEqual(len(source.poll(1.0)), 4)

    def test_a_receiver_error_does_not_kill_the_thread(self) -> None:
        class FailingReceiver(FakeReceiver):
            def __init__(self) -> None:
                super().__init__([])
                self.calls = 0

            def receive(self) -> bytes | None:
                self.calls += 1
                if self.calls < 3:
                    raise BackendError("simulated transport failure")
                return super().receive()

        receiver = FailingReceiver()
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        receiver.push(encode_command_datagram(wire.CommandKind.CENTER, 1))
        commands = self.drain(source, 1.0, 1)
        self.assertEqual(len(commands), 1)
        self.assertGreaterEqual(source.stats.receiver_errors, 2)

    def test_stop_joins_cleanly_and_closes_the_socket(self) -> None:
        receiver = FakeReceiver([])
        source = NetworkCommandSource(receiver, DiagnosticLog("test"))
        source.start()
        self.assertTrue(source.stop(timeout_s=2.0))
        self.assertTrue(receiver.closed)

    def test_real_socket_round_trip(self) -> None:
        backend = PurePythonBackend()
        self.addCleanup(backend.close)
        source = NetworkCommandSource(
            backend.open_datagram_receiver("127.0.0.1", 45530, 50), DiagnosticLog("test"))
        source.start()
        self.addCleanup(source.stop)
        client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(client.close)
        client.sendto(encode_command_datagram(wire.CommandKind.MOVE, 1,
                                              pan_rate_rad_s=0.42), ("127.0.0.1", 45530))
        command = self.drain(source, 1.0, 1)[0]
        self.assertAlmostEqual(command.pan_rate_rad_s, 0.42)


if __name__ == "__main__":
    unittest.main(verbosity=2)
