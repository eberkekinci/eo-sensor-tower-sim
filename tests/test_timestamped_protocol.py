"""Custom-codec byte layouts, error recovery, and real UDP round trips."""
from __future__ import annotations

import math
from pathlib import Path
import socket
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_network.protocol import (  # noqa: E402
    COMMAND_MOVE, KIND_ENCODER, KIND_LRF, EncoderValues, LrfValues, ProtocolError,
    TelemetryRecord, load_command_protocol, load_telemetry_protocol,
)
from eo_network.protocols import example_timestamped as custom  # noqa: E402
from eo_network.protocols.eot1 import Eot1TelemetryProtocol  # noqa: E402


class TimestampedProtocolTests(unittest.TestCase):
    def test_lrf_exact_bytes_preserve_64_bit_sequence_and_simulation_timestamp(self) -> None:
        packet = custom.LrfPacket(2**40+7, 123_456_789_012, 123.5, True)
        encoded = custom.encode_lrf(packet)
        self.assertEqual(len(encoded), 30)
        self.assertEqual(encoded, b"ELRF\x01" + struct.pack("<QQdB", packet.seq, packet.sim_time_ns, 123.5, 1))
        self.assertEqual(custom.decode_lrf(encoded), packet)
        invalid = custom.LrfPacket(8, 456, math.inf, False)
        self.assertEqual(custom.decode_lrf(custom.encode_lrf(invalid)), invalid)

    def test_custom_lrf_falls_back_to_exact_eot1_for_other_records(self) -> None:
        protocol = load_telemetry_protocol("eo_network.protocols.example_timestamped:TimestampedLrfProtocol")
        lrf = TelemetryRecord(KIND_LRF, "lrf_range", 7, 8_000_000, 720, LrfValues(45.0, True))
        self.assertEqual(custom.decode_lrf(tuple(protocol.encode(lrf))[0].payload),
                         custom.LrfPacket(7, 8_000_000, 45.0, True))
        encoder = TelemetryRecord(KIND_ENCODER, "pan_tilt_state", 7, 8_000_000, 720, EncoderValues(0.1, -0.2))
        self.assertEqual(tuple(protocol.encode(encoder)), tuple(Eot1TelemetryProtocol().encode(encoder)))

    def test_rate_commands_have_exact_size_byte_order_and_sequence(self) -> None:
        protocol = load_command_protocol("eo_network.protocols.example_timestamped:RateCommandProtocol")
        encoded = custom.encode_rate_command(2**40+5, 0.25, -0.125)
        self.assertEqual(len(encoded), 29)
        self.assertEqual(encoded, b"ERAT\x01" + struct.pack("<Qdd", 2**40+5, 0.25, -0.125))
        decoded = protocol.decode(encoded)
        self.assertEqual((decoded.kind, decoded.seq, decoded.pan_rate_rad_s, decoded.tilt_rate_rad_s),
                         (COMMAND_MOVE, 2**40+5, 0.25, -0.125))
        self.assertTrue(math.isnan(protocol.decode(custom.encode_rate_command(9, math.nan, 0)).pan_rate_rad_s))

    def test_bad_sizes_magic_version_and_flags_are_refused_then_valid_input_recovers(self) -> None:
        lrf = custom.encode_lrf(custom.LrfPacket(1, 8_000_000, 10, True))
        rate = custom.encode_rate_command(1, 0.1, 0.2)
        for decoder, valid in ((custom.decode_lrf, lrf), (custom.RateCommandProtocol().decode, rate)):
            for malformed in (valid[:-1], valid+b"\0", b"BAD!"+valid[4:], valid[:4]+b"\x02"+valid[5:]):
                with self.subTest(data=malformed), self.assertRaises(ProtocolError):
                    decoder(malformed)
            decoder(valid)
        with self.assertRaisesRegex(ProtocolError, "bad_flag"):
            custom.decode_lrf(lrf[:-1]+b"\x02")

    def test_custom_packets_round_trip_through_real_udp_sockets(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(1)
            lrf = custom.LrfPacket(42, 1_280_000_000, 88.25, True)
            sender.sendto(custom.encode_lrf(lrf), receiver.getsockname())
            self.assertEqual(custom.decode_lrf(receiver.recv(2048)), lrf)
            sender.sendto(custom.encode_rate_command(43, 0.1, -0.2), receiver.getsockname())
            command = custom.RateCommandProtocol().decode(receiver.recv(2048))
            self.assertEqual((command.seq, command.pan_rate_rad_s, command.tilt_rate_rad_s), (43, 0.1, -0.2))


if __name__ == "__main__":
    unittest.main()
