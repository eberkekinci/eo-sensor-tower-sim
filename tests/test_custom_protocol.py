'Unit tests for the protocol seam: the point where an integrator defines bytes.'

from __future__ import annotations

import math
import struct
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

import yaml  # noqa: E402

from eo_acquisition.diagnostics import DiagnosticLog  # noqa: E402
from eo_acquisition.samples import (  # noqa: E402
    ImuSample,
    LrfSample,
    PanTiltState,
    Provenance,
    SampleMeta,
)
from eo_gimbal_control.commands import MovementCommand  # noqa: E402
from eo_network import protocol as proto  # noqa: E402
from eo_network import wire  # noqa: E402
from eo_network.backends import TransportStats  # noqa: E402
from eo_network.command_source import NetworkCommandSource  # noqa: E402
from eo_network.config import build_network_config  # noqa: E402
from eo_network.protocols import example_compact as compact  # noqa: E402
from eo_network.protocols.eot1 import Eot1CommandProtocol, Eot1TelemetryProtocol  # noqa: E402
from eo_network.senders import (  # noqa: E402
    ChannelRouter,
    GimbalStateSender,
    TelemetrySender,
)


def meta(stream: str, seq: int, sim_time_s: float) -> SampleMeta:
    return SampleMeta(stream, seq, sim_time_s, Provenance.NATIVE)


def gimbal_report():
    from eo_gimbal_control.safety import GimbalStateReport, LimitState, SafetyState

    return GimbalStateReport(
        sim_timestamp=1.0, pan_position_rad=0.5, tilt_position_rad=-0.25,
        pan_rate_cmd_rad_s=0.3, tilt_rate_cmd_rad_s=0.0,
        pan_rate_meas_rad_s=0.29, tilt_rate_meas_rad_s=None, command_age_s=0.016,
        pan_limit_state=LimitState.OK, tilt_limit_state=LimitState.APPROACH_MAX,
        safety_state=SafetyState.ACTIVE, active_fov_cam1_rad=math.radians(70.0),
        active_fov_cam2_rad=math.radians(40.0), active_fov_cam3_rad=math.radians(8.0),
        last_accepted_seq=99, accepted_commands=100, rejected_commands=3)


class RecordingDatagramSender:
    def __init__(self) -> None:
        self.datagrams: list[bytes] = []
        self.closed = False

    def send(self, data: bytes) -> None:
        self.datagrams.append(data)

    def stats(self) -> TransportStats:
        return TransportStats(packets=len(self.datagrams))

    def close(self) -> None:
        self.closed = True


class FakeReceiver:
    def __init__(self, datagrams: list[bytes]) -> None:
        self._pending = list(datagrams)
        self.closed = False

    def receive(self) -> bytes | None:
        if self._pending:
            return self._pending.pop(0)
        time.sleep(0.002)
        return None

    def stats(self) -> TransportStats:
        return TransportStats()

    def close(self) -> None:
        self.closed = True


def clock():
    document = yaml.safe_load((ROOT / "config" / "network.yaml").read_text(encoding="utf-8"))
    return build_network_config(document).clock


# ---------------------------------------------------------------------------
# The refactor changed no bytes
# ---------------------------------------------------------------------------
class Eot1IsUnchangedTests(unittest.TestCase):
    """Each case builds the datagram the pre-seam code built, and compares."""

    def setUp(self) -> None:
        self.clock = clock()
        self.sink = RecordingDatagramSender()
        self.log = DiagnosticLog("test")

    def test_imu_bytes_are_identical(self) -> None:
        sample = ImuSample(meta("payload_imu", 5, 0.008), (0.1, 0.2, 0.3),
                           (1.0, 2.0, 3.0), (0.0, 0.0, -9.81))
        TelemetrySender("payload_imu", proto.KIND_IMU, self.sink, self.clock,
                        self.log, Eot1TelemetryProtocol()).consume(sample)
        expected = wire.encode(
            wire.MessageType.PAYLOAD_IMU, 5, 8_000_000, 720,
            wire.encode_imu((0.1, 0.2, 0.3), (1.0, 2.0, 3.0), (0.0, 0.0, -9.81)))
        self.assertEqual(self.sink.datagrams[0], expected)

    def test_vehicle_imu_uses_its_own_message_type(self) -> None:
        # The two IMUs share a record kind and are told apart by stream name;
        # getting this wrong would silently label one stream as the other.
        sample = ImuSample(meta("vehicle_imu", 5, 0.008), (0.0,) * 3, (0.0,) * 3, (0.0,) * 3)
        TelemetrySender("vehicle_imu", proto.KIND_IMU, self.sink, self.clock,
                        self.log, Eot1TelemetryProtocol()).consume(sample)
        header, _ = wire.decode(self.sink.datagrams[0])
        self.assertEqual(header.message_type, wire.MessageType.VEHICLE_IMU)

    def test_lrf_bytes_are_identical(self) -> None:
        TelemetrySender("lrf_range", proto.KIND_LRF, self.sink, self.clock,
                        self.log, Eot1TelemetryProtocol()).consume(
            LrfSample(meta("lrf_range", 1, 0.04), 87.25, True))
        self.assertEqual(self.sink.datagrams[0], wire.encode(
            wire.MessageType.LRF_RANGE, 1, 40_000_000, 3600, wire.encode_lrf(87.25, True)))

    def test_encoder_bytes_are_identical(self) -> None:
        TelemetrySender("pan_tilt_state", proto.KIND_ENCODER, self.sink, self.clock,
                        self.log, Eot1TelemetryProtocol()).consume(
            PanTiltState(meta("pan_tilt_state", 2, 0.008), -0.5, 0.25))
        self.assertEqual(self.sink.datagrams[0], wire.encode(
            wire.MessageType.PAN_TILT_STATE, 2, 8_000_000, 720,
            wire.encode_pan_tilt(-0.5, 0.25)))

    def test_gimbal_state_bytes_are_identical(self) -> None:
        GimbalStateSender(self.sink, self.clock, self.log,
                          Eot1TelemetryProtocol()).consume(gimbal_report())
        expected = wire.encode(
            wire.MessageType.GIMBAL_STATE, 1, 1_000_000_000,
            self.clock.ticks_for_ns(1_000_000_000),
            wire.encode_gimbal_state(
                pan_position_rad=0.5, tilt_position_rad=-0.25, pan_rate_cmd_rad_s=0.3,
                tilt_rate_cmd_rad_s=0.0, pan_rate_meas_rad_s=0.29,
                tilt_rate_meas_rad_s=None, command_age_s=0.016,
                active_fov_cam1_rad=math.radians(70.0),
                active_fov_cam2_rad=math.radians(40.0),
                active_fov_cam3_rad=math.radians(8.0),
                pan_limit_state=0, tilt_limit_state=3, safety_state=1,
                last_accepted_seq=99, accepted_commands=100, rejected_commands=3))
        self.assertEqual(self.sink.datagrams[0], expected)

    def test_an_absent_optional_still_encodes_as_absent(self) -> None:
        # The presence bitmask is the one place a neutral `None` could quietly
        # become a real-looking 0.0 on the wire.
        GimbalStateSender(self.sink, self.clock, self.log,
                          Eot1TelemetryProtocol()).consume(gimbal_report())
        decoded = wire.decode_gimbal_state(wire.decode(self.sink.datagrams[0])[1])
        self.assertIsNone(decoded["tilt_rate_meas_rad_s"])
        self.assertAlmostEqual(decoded["pan_rate_meas_rad_s"], 0.29)

    def test_command_decoding_is_unchanged(self) -> None:
        datagram = wire.encode(
            wire.MessageType.COMMAND, 42, 0, 0,
            wire.encode_command(wire.CommandKind.MOVE, pan_rate_rad_s=0.25,
                                tilt_rate_rad_s=-0.1))
        request = Eot1CommandProtocol().decode(datagram)
        self.assertEqual(request.kind, proto.COMMAND_MOVE)
        self.assertEqual(request.seq, 42)
        self.assertAlmostEqual(request.pan_rate_rad_s, 0.25)

    def test_a_malformed_command_is_a_counted_refusal(self) -> None:
        with self.assertRaises(proto.ProtocolError) as raised:
            Eot1CommandProtocol().decode(b"XXXX" + bytes(40))
        self.assertEqual(raised.exception.reason, "bad_magic")

    def test_header_has_documented_big_endian_byte_order_and_exact_size(self) -> None:
        datagram = wire.encode(
            wire.MessageType.LRF_RANGE, 0x0102030405060708,
            0x1112131415161718, 0x21222324, wire.encode_lrf(1.0, True))
        self.assertEqual(len(datagram), wire.HEADER_BYTES + 9)
        self.assertEqual(datagram[8:16], bytes.fromhex("0102030405060708"))
        self.assertEqual(datagram[16:24], bytes.fromhex("1112131415161718"))
        self.assertEqual(datagram[24:28], bytes.fromhex("21222324"))
        self.assertEqual(struct.unpack("!d", datagram[32:40])[0], 1.0)


# ---------------------------------------------------------------------------
# The shipped second implementation
# ---------------------------------------------------------------------------
class ExampleCompactTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = clock()
        self.sink = RecordingDatagramSender()
        self.log = DiagnosticLog("test")

    def test_angles_are_converted_to_degrees(self) -> None:
        TelemetrySender("pan_tilt_state", proto.KIND_ENCODER, self.sink, self.clock,
                        self.log, compact.CompactTelemetryProtocol()).consume(
            PanTiltState(meta("pan_tilt_state", 2, 0.008), math.radians(30.0),
                         math.radians(-12.5)))
        message_id, counter, _flags, payload = compact.unframe(self.sink.datagrams[0])
        pan_deg, tilt_deg = compact._ENCODER.unpack(payload)
        self.assertEqual(message_id, compact.MSG_ENCODER)
        self.assertEqual(counter, 2)
        self.assertAlmostEqual(pan_deg, 30.0, places=4)
        self.assertAlmostEqual(tilt_deg, -12.5, places=4)

    def test_a_record_kind_with_no_message_emits_nothing(self) -> None:
        # Camera metadata has no message in this protocol. Opting out must send
        # zero datagrams, not an empty one.
        record = proto.TelemetryRecord(
            kind=proto.KIND_CAMERA_METADATA, stream="cam1", seq=1,
            sim_time_ns=0, rtp_timestamp=0,
            values=proto.CameraMetadataValues(1, "cam1", False, 640, 512,
                                              math.radians(70.0), 0x0E051001, 96))
        self.assertEqual(list(compact.CompactTelemetryProtocol().encode(record)), [])

    def test_lrf_validity_travels_in_the_flag_byte(self) -> None:
        for in_range in (True, False):
            sink = RecordingDatagramSender()
            TelemetrySender("lrf_range", proto.KIND_LRF, sink, self.clock, self.log,
                            compact.CompactTelemetryProtocol()).consume(
                LrfSample(meta("lrf_range", 1, 0.04), 87.25, in_range))
            _id, _counter, flags, payload = compact.unframe(sink.datagrams[0])
            self.assertEqual(bool(flags & compact.FLAG_VALID), in_range)
            self.assertAlmostEqual(compact._LRF.unpack(payload)[0], 87.25, places=3)

    def test_a_substituted_optional_is_flagged_not_silently_zero(self) -> None:
        GimbalStateSender(self.sink, self.clock, self.log,
                          compact.CompactTelemetryProtocol()).consume(gimbal_report())
        _id, _counter, flags, _payload = compact.unframe(self.sink.datagrams[0])
        self.assertFalse(flags & compact.FLAG_RATE_MEASURED,
                         "tilt rate was absent, so the measured-rate flag must be clear")
        self.assertTrue(flags & compact.FLAG_AGE_KNOWN)

    def test_the_sixteen_bit_counter_wraps(self) -> None:
        TelemetrySender("pan_tilt_state", proto.KIND_ENCODER, self.sink, self.clock,
                        self.log, compact.CompactTelemetryProtocol()).consume(
            PanTiltState(meta("pan_tilt_state", 65_540, 0.008), 0.0, 0.0))
        self.assertEqual(compact.unframe(self.sink.datagrams[0])[1], 4)

    def test_a_corrupted_byte_fails_the_checksum(self) -> None:
        datagram = bytearray(compact.encode_command("move", 1, pan_rate_rad_s=0.1))
        datagram[8] ^= 0xFF
        with self.assertRaises(proto.ProtocolError) as raised:
            compact.CompactCommandProtocol().decode(bytes(datagram))
        self.assertEqual(raised.exception.reason, "bad_checksum")

    def test_commands_round_trip_through_degrees(self) -> None:
        datagram = compact.encode_command("move", 7, pan_rate_rad_s=0.25,
                                          tilt_rate_rad_s=-0.1)
        request = compact.CompactCommandProtocol().decode(datagram)
        self.assertEqual((request.kind, request.seq), (proto.COMMAND_MOVE, 7))
        self.assertAlmostEqual(request.pan_rate_rad_s, 0.25, places=6)
        self.assertAlmostEqual(request.tilt_rate_rad_s, -0.1, places=6)

    def test_an_unrelated_message_is_ignored_rather_than_refused(self) -> None:
        self.assertIsNone(
            compact.CompactCommandProtocol().decode(compact.frame(0x7F, 1, 0, b"\x00")))

    def test_truncated_compact_command_is_refused(self) -> None:
        datagram = compact.encode_command("move", 1, pan_rate_rad_s=0.1)
        with self.assertRaises(proto.ProtocolError) as raised:
            compact.CompactCommandProtocol().decode(datagram[:-1])
        self.assertIn(raised.exception.reason, ("length_mismatch", "bad_checksum"))


# ---------------------------------------------------------------------------
# Loading a protocol that lives outside this repository
# ---------------------------------------------------------------------------
FOREIGN_MODULE = '''
from eo_network.protocol import (
    COMMAND_MOVE, CommandProtocolBase, CommandRequest, Datagram, ProtocolError,
    TelemetryProtocolBase,
)

class ForeignTelemetry(TelemetryProtocolBase):
    def describe(self):
        return "a protocol from outside the repository"

    def extra_channels(self):
        return ("gimbal_state",)

    def encode(self, record):
        return (Datagram(b"FOREIGN:" + record.stream.encode()),)


class ForeignCommands(CommandProtocolBase):
    def decode(self, datagram):
        if datagram == b"boom":
            raise RuntimeError("a bug in integrator code")
        if not datagram.startswith(b"PAN "):
            raise ProtocolError("bad_prefix", "expected b'PAN '.")
        return CommandRequest(kind=COMMAND_MOVE, seq=1,
                              pan_rate_rad_s=float(datagram[4:]))


class NotAProtocol:
    pass
'''


class ForeignProtocolTests(unittest.TestCase):
    """The `module:ClassName` path, loaded from a directory outside the project."""

    @classmethod
    def setUpClass(cls) -> None:
        import tempfile

        cls._tmp = tempfile.TemporaryDirectory()
        path = Path(cls._tmp.name)
        (path / "foreign_icd.py").write_text(FOREIGN_MODULE, encoding="utf-8")
        sys.path.insert(0, str(path))

    @classmethod
    def tearDownClass(cls) -> None:
        sys.path.remove(str(Path(cls._tmp.name)))
        cls._tmp.cleanup()

    def test_a_foreign_telemetry_protocol_loads_and_encodes(self) -> None:
        instance = proto.load_telemetry_protocol("foreign_icd:ForeignTelemetry")
        sink = RecordingDatagramSender()
        TelemetrySender("lrf_range", proto.KIND_LRF, sink, clock(),
                        DiagnosticLog("test"), instance).consume(
            LrfSample(meta("lrf_range", 1, 0.04), 5.0, True))
        self.assertEqual(sink.datagrams, [b"FOREIGN:lrf_range"])
        self.assertEqual(proto.describe(instance), "a protocol from outside the repository")
        self.assertEqual(proto.extra_channels(instance), ("gimbal_state",))

    def test_a_foreign_command_protocol_reaches_the_safety_layer_unchanged(self) -> None:
        # The point of the seam: a completely different wire format still becomes
        # the same transport-independent command object.
        source = NetworkCommandSource(
            FakeReceiver([b"PAN 0.5"]), DiagnosticLog("test"),
            command_protocol=proto.load_command_protocol("foreign_icd:ForeignCommands"))
        source.start()
        try:
            commands = self._drain(source, now_s=1.25)
        finally:
            source.stop()
        self.assertEqual(len(commands), 1)
        self.assertIsInstance(commands[0], MovementCommand)
        self.assertAlmostEqual(commands[0].pan_rate_rad_s, 0.5)
        self.assertEqual(commands[0].sim_timestamp, 1.25,
                         "the controller's reception time is authoritative, not the sender's")

    def test_a_refusal_is_counted_by_its_own_reason(self) -> None:
        source = NetworkCommandSource(
            FakeReceiver([b"nope"]), DiagnosticLog("test"),
            command_protocol=proto.load_command_protocol("foreign_icd:ForeignCommands"))
        source.start()
        try:
            self._wait(lambda: source.stats.malformed == 1)
        finally:
            source.stop()
        self.assertEqual(source.stats.reasons["bad_prefix"], 1)

    def test_a_protocol_that_raises_does_not_kill_the_channel(self) -> None:
        # Integrator code with a bug must cost one datagram, not the whole
        # command channel: a silently dead channel is a safety problem.
        receiver = FakeReceiver([b"boom", b"PAN 0.25"])
        source = NetworkCommandSource(
            receiver, DiagnosticLog("test"),
            command_protocol=proto.load_command_protocol("foreign_icd:ForeignCommands"))
        source.start()
        try:
            commands = self._drain(source, now_s=2.0)
        finally:
            source.stop()
        self.assertEqual(source.stats.reasons["protocol_exception"], 1)
        self.assertEqual(len(commands), 1, "the datagram after the bug still arrived")

    def test_an_unimportable_protocol_names_its_configuration_key(self) -> None:
        with self.assertRaises(proto.ProtocolLoadError) as raised:
            proto.load_telemetry_protocol("no_such_module:Thing")
        message = str(raised.exception)
        self.assertIn("network.protocol", message)
        self.assertIn("PYTHONPATH", message)

    def test_a_bare_name_that_is_not_a_builtin_lists_the_builtins(self) -> None:
        with self.assertRaises(proto.ProtocolLoadError) as raised:
            proto.load_telemetry_protocol("eot2")
        self.assertIn("eot1", str(raised.exception))
        self.assertIn("module:ClassName", str(raised.exception))

    def test_a_missing_attribute_lists_what_the_module_has(self) -> None:
        with self.assertRaises(proto.ProtocolLoadError) as raised:
            proto.load_telemetry_protocol("foreign_icd:Missing")
        self.assertIn("ForeignTelemetry", str(raised.exception))

    def test_an_object_without_encode_is_refused_at_load(self) -> None:
        with self.assertRaises(proto.ProtocolLoadError) as raised:
            proto.load_telemetry_protocol("foreign_icd:NotAProtocol")
        self.assertIn("encode(record)", str(raised.exception))

    def _wait(self, predicate, timeout_s: float = 2.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.005)
        raise AssertionError("condition not reached within the timeout")

    def _drain(self, source: NetworkCommandSource, now_s: float,
               timeout_s: float = 2.0) -> list:
        deadline = time.monotonic() + timeout_s
        collected: list = []
        while time.monotonic() < deadline and not collected:
            collected.extend(source.poll(now_s))
            time.sleep(0.005)
        return collected


# ---------------------------------------------------------------------------
# Channel routing
# ---------------------------------------------------------------------------
class ChannelRoutingTests(unittest.TestCase):
    def test_a_named_channel_is_used_when_the_protocol_asks_for_one(self) -> None:
        class TwoChannel(proto.TelemetryProtocolBase):
            def encode(self, record):
                return (proto.Datagram(b"default"),
                        proto.Datagram(b"named", channel="gimbal_state"))

        default, named = RecordingDatagramSender(), RecordingDatagramSender()
        TelemetrySender("lrf_range", proto.KIND_LRF, default, clock(),
                        DiagnosticLog("test"), TwoChannel(),
                        ChannelRouter({"gimbal_state": named})).consume(
            LrfSample(meta("lrf_range", 1, 0.04), 1.0, True))
        self.assertEqual(default.datagrams, [b"default"])
        self.assertEqual(named.datagrams, [b"named"])

    def test_an_unopened_channel_says_how_to_configure_it(self) -> None:
        with self.assertRaises(ValueError) as raised:
            ChannelRouter({"gimbal_state": RecordingDatagramSender()}).get("nowhere")
        message = str(raised.exception)
        self.assertIn("extra_channels()", message)
        self.assertIn("network.outbound.telemetry", message)


class CommandRequestTests(unittest.TestCase):
    def test_an_unknown_kind_is_refused_at_construction(self) -> None:
        # Caught where the mistake is, rather than as an AssertionError deep in
        # the command source.
        with self.assertRaises(ValueError) as raised:
            proto.CommandRequest(kind="wiggle", seq=1)
        self.assertIn("move", str(raised.exception))


class PartialProtocolTests(unittest.TestCase):
    """A protocol that handles some record kinds and not others."""

    def setUp(self) -> None:
        self.clock = clock()
        self.log = DiagnosticLog("test")

    def encoder_sample(self):
        return PanTiltState(meta("pan_tilt_state", 2, 0.008), -0.5, 0.25)

    def send(self, instance, stream=None, kind=None, sample=None):
        sink = RecordingDatagramSender()
        TelemetrySender(stream or "pan_tilt_state", kind or proto.KIND_ENCODER, sink,
                        self.clock, self.log, instance).consume(
            sample if sample is not None else self.encoder_sample())
        return sink.datagrams

    def test_delegating_to_super_keeps_eot1_byte_for_byte(self) -> None:
        class LrfOnly(proto.TelemetryProtocolBase):
            def encode(self, record):
                if record.kind == proto.KIND_LRF:
                    return (proto.Datagram(b"mine"),)
                return super().encode(record)

        self.assertEqual(
            self.send(LrfOnly(), "lrf_range", proto.KIND_LRF,
                      LrfSample(meta("lrf_range", 1, 0.04), 87.25, True)),
            [b"mine"])
        # The record it does not handle is byte-identical to plain EOT1.
        self.assertEqual(self.send(LrfOnly()), self.send(Eot1TelemetryProtocol()))

    def test_returning_empty_transmits_nothing(self) -> None:
        # The other legitimate choice, and it must stay silent rather than
        # falling back: a deliberately disabled stream is a real use.
        class Silent(proto.TelemetryProtocolBase):
            def encode(self, record):
                return ()

        self.assertEqual(self.send(Silent()), [])

    def test_falling_off_the_end_names_both_alternatives(self) -> None:
        # The likeliest mistake in a partial protocol. Without this it surfaces
        # as "'NoneType' object is not iterable", once per sample at 125 Hz.
        class ForgotToReturn(proto.TelemetryProtocolBase):
            def encode(self, record):
                if record.kind == proto.KIND_LRF:
                    return (proto.Datagram(b"mine"),)

        with self.assertRaises(ValueError) as raised:
            self.send(ForgotToReturn())
        message = str(raised.exception)
        self.assertIn("returned None", message)
        self.assertIn("return ()", message)
        self.assertIn("super().encode(record)", message)
        self.assertIn("pan_tilt_state", message)


class SharedInstanceTests(unittest.TestCase):
    """One protocol object serves every stream, on every sender thread."""

    def test_the_same_instance_encodes_every_stream(self) -> None:
        # Documented in docs/how-to/custom-codecs.md §5, and worth pinning: a protocol
        # holding unguarded mutable state would be a race, not a slow bug.
        class Counting(proto.TelemetryProtocolBase):
            def __init__(self):
                self.streams = []

            def encode(self, record):
                self.streams.append(record.stream)
                return (proto.Datagram(b"x"),)

        shared = Counting()
        for stream, kind, sample in (
            ("payload_imu", proto.KIND_IMU,
             ImuSample(meta("payload_imu", 1, 0.008), (0.0,) * 3, (0.0,) * 3, (0.0,) * 3)),
            ("lrf_range", proto.KIND_LRF, LrfSample(meta("lrf_range", 1, 0.04), 1.0, True)),
            ("pan_tilt_state", proto.KIND_ENCODER,
             PanTiltState(meta("pan_tilt_state", 1, 0.008), 0.0, 0.0)),
        ):
            TelemetrySender(stream, kind, RecordingDatagramSender(), clock(),
                            DiagnosticLog("test"), shared).consume(sample)
        self.assertEqual(shared.streams, ["payload_imu", "lrf_range", "pan_tilt_state"])


if __name__ == "__main__":
    unittest.main()
