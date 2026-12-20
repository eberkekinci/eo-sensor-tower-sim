"""Debug truth stream: wire layout, EOT1 and custom codecs, the scene's sender and start rules."""
from __future__ import annotations

import json
import math
import socket
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
import numpy as np

from eo_debug.analysis.truth import quaternion_matrix, ypr_matrix
from eo_debug.ground_truth import truth_layout, truth_values
from eo_debug.truth_stream import RowLayout, TruthStreamSender, matrix_quaternion, target_descriptors
from eo_network import protocol as proto, wire
from eo_network.config import Endpoint
from eo_network.protocols.eot1 import Eot1TelemetryProtocol
from eo_network.protocols.example_compact import CompactTelemetryProtocol
from eo_runtime.preflight import check_scene_truth
from eo_scenarios.targets import TargetState

POSE = proto.WorldPoseValues((1.0, -2.0, 0.5), (0.0, 0.0, math.sin(0.3), math.cos(0.3)))


def target(index: int, target_class: str = "traffic", *, name: str | None = None) -> proto.SceneTargetValues:
    velocity = (1.0, 2.0, 0.25) if target_class == "fleet" else None
    return proto.SceneTargetValues(name or f"sumo_vehicle{index}", target_class, (10.0 + index, 2.5, 0.75),
                                   (0.1*index, 0.0, 0.0), velocity, (0.0, 0.0, 0.6), (2.2, 0.9, 0.6))


def record(values: proto.SceneTruthValues, seq: int = 7) -> proto.TelemetryRecord:
    return proto.TelemetryRecord(proto.KIND_SCENE_TRUTH, "scene_truth", seq, 56_000_000, 0, values)


class WireTests(unittest.TestCase):
    def test_message_type_8_is_scene_truth(self):
        self.assertEqual(int(wire.MessageType.SCENE_TRUTH), 8)

    def test_parts_split_in_order_and_fit_one_datagram(self):
        # Longest ids: every part must still fit one 1472-byte datagram.
        targets = tuple(target(i, name=f"{i:02d}" + "x"*(wire.TRUTH_MAX_ID_BYTES - 2)) for i in range(17))
        datagrams = Eot1TelemetryProtocol().encode(record(proto.SceneTruthValues(POSE, POSE, targets)))
        self.assertEqual(len(datagrams), 3)
        self.assertTrue(all(len(d.payload) <= wire.MAX_DATAGRAM_BYTES for d in datagrams))
        parts = [Eot1TelemetryProtocol().decode(d.payload, "scene_truth") for d in datagrams]
        self.assertEqual([p.values.part_index for p in parts], [0, 1, 2])
        self.assertEqual({p.values.part_count for p in parts}, {3})
        self.assertEqual(sum((p.values.targets for p in parts), ()), targets)
        self.assertTrue(all(p.values.sensor_head == POSE and p.values.vehicle == POSE for p in parts))
        self.assertEqual({(p.seq, p.sim_time_ns, p.kind, p.stream) for p in parts},
                         {(7, 56_000_000, proto.KIND_SCENE_TRUTH, "scene_truth")})

    def test_round_trip_keeps_optional_fields_and_empty_steps(self):
        protocol = Eot1TelemetryProtocol()
        fleet = target(0, "fleet", name="single_target")
        unsized = replace(target(1, "pedestrian", name="pedestrian0"), box_centre_m=None, box_half_size_m=None)
        for values in (proto.SceneTruthValues(None, POSE, (fleet, unsized)), proto.SceneTruthValues(None, None, ())):
            (datagram,) = protocol.encode(record(values))
            decoded = protocol.decode(datagram.payload, "scene_truth").values
            self.assertEqual(decoded.targets, values.targets)
            self.assertEqual((decoded.vehicle, decoded.sensor_head), (values.vehicle, values.sensor_head))

    def test_malformed_parts_are_refused_by_reason(self):
        payload = wire.encode_scene_truth(0, 1, 1, None, POSE, [target(0)])
        cases = {"bad_payload_length": [payload[:-1], payload + b"\0"],
                 "bad_part": [b"\x01\x01" + payload[2:]],
                 "bad_truth_flags": [payload[:5] + b"\x80" + payload[6:]],
                 "bad_target_count": [payload[:4] + b"\x09" + payload[5:]]}
        class_at = 6 + 56 + 1 + len("sumo_vehicle0")
        cases["bad_target_class"] = [payload[:class_at] + b"\x09" + payload[class_at + 1:]]
        for reason, samples in cases.items():
            for sample in samples:
                with self.subTest(reason=reason), self.assertRaises(wire.WireError) as caught:
                    wire.decode_scene_truth(sample)
                self.assertEqual(caught.exception.reason, reason)
        for bad, reason in ((replace(target(0), position_m=(math.nan, 0.0, 0.0)), "non_finite_truth"),
                            (replace(target(0), target_id="has space\n"), "bad_target_id"),
                            (replace(target(0), target_class="boat"), "bad_target_class")):
            with self.subTest(reason=reason), self.assertRaises(wire.WireError) as caught:
                wire.encode_scene_truth(0, 1, 1, None, None, [bad])
            self.assertEqual(caught.exception.reason, reason)
        with self.assertRaises(proto.ProtocolError) as caught:
            Eot1TelemetryProtocol().decode(wire.encode(wire.MessageType.SCENE_TRUTH, 1, 0, 0, payload[:-1]),
                                           "scene_truth")
        self.assertEqual(caught.exception.reason, "bad_payload_length")


class JsonTruthProtocol(proto.TelemetryProtocolBase):
    """A custom codec that changes scene_truth only (both halves) and keeps EOT1 elsewhere."""

    def encode(self, record):
        if record.kind != proto.KIND_SCENE_TRUTH:
            return super().encode(record)
        v = record.values
        body = {"t": record.sim_time_ns, "head": [list(v.sensor_head.translation_m), list(v.sensor_head.rotation_xyzw)],
                "targets": [[t.target_id, t.target_class, list(t.position_m), list(t.yaw_pitch_bank_rad)]
                            for t in v.targets]}
        return (proto.Datagram(json.dumps(body).encode("ascii")),)

    def decode(self, datagram, channel):
        if channel != "scene_truth":
            return super().decode(datagram, channel)
        body = json.loads(datagram)
        head = proto.WorldPoseValues(tuple(body["head"][0]), tuple(body["head"][1]))
        targets = tuple(proto.SceneTargetValues(i, c, tuple(p), tuple(a), None, None, None)
                        for i, c, p, a in body["targets"])
        return proto.TelemetryRecord(proto.KIND_SCENE_TRUTH, "scene_truth", 0, body["t"], 0,
                                     proto.SceneTruthValues(None, head, targets))


class CodecTests(unittest.TestCase):
    def test_custom_codec_decode_hook_reads_its_own_layout(self):
        values = proto.SceneTruthValues(None, POSE, (replace(target(0, "fleet", name="single_target"),
                                                             velocity_m_s=None, box_centre_m=None,
                                                             box_half_size_m=None),))
        protocol = JsonTruthProtocol()
        (datagram,) = protocol.encode(record(values))
        decoded = protocol.decode(datagram.payload, "scene_truth")
        self.assertEqual(decoded.values, values)
        self.assertEqual(decoded.sim_time_ns, 56_000_000)
        lrf = proto.TelemetryRecord(proto.KIND_LRF, "lrf_range", 5, 8_000_000, 720, proto.LrfValues(42.0, True))
        (eot1,) = protocol.encode(lrf)
        self.assertEqual(protocol.decode(eot1.payload, "lrf_range"), lrf)   # EOT1 for unchanged channels

    def test_base_class_delegates_scene_truth_to_eot1(self):
        class Unchanged(proto.TelemetryProtocolBase):
            pass
        values = proto.SceneTruthValues(POSE, POSE, (target(0),))
        (datagram,) = Unchanged().encode(record(values))
        self.assertEqual(Unchanged().decode(datagram.payload, "scene_truth").values, values)


class SenderTests(unittest.TestCase):
    def setUp(self):
        self.states = [TargetState((5.0, 6.0, 7.0), 0.3, -0.1, 0.2, (1.0, -1.0, 0.5), 1.5)]
        self.records = [{"id": "single_target", "class": "fleet", "bounds_min_m": [-0.2, -0.2, -0.1],
                         "bounds_max_m": [0.2, 0.2, 0.1]},
                        {"id": "sumo_vehicle0", "class": "traffic", "bounds_min_m": None, "bounds_max_m": None},
                        {"id": "pedestrian0", "class": "pedestrian", "bounds_min_m": [-0.3, -0.3, 0.0],
                         "bounds_max_m": [0.3, 0.3, 1.8]}]
        self.head_r = ypr_matrix(np.array(0.4), np.array(-0.2), np.array(0.05))
        self.layout = RowLayout(["vehicle", "sensor_head"], 1, 1, 2, 0.008)

    def row(self, now: float) -> tuple:
        head = ((0.1, 0.2, 0.9), tuple(self.head_r.ravel()))
        vehicle = ((0.0, 0.0, 0.2), tuple(np.eye(3).ravel()))
        traffic = [((20.0, 1.0, 0.3), (math.cos(0.7), math.sin(0.7)))]
        walkers = [((3.0, 4.0, 0.0), (math.cos(-1.0), math.sin(-1.0)))]
        readback = [((5.0, 6.0, 7.0), tuple(np.eye(3).ravel()))]
        return truth_values(now, [vehicle, head], self.states, traffic, walkers, readback)

    def test_layout_matches_truth_layout(self):
        fields, _ = truth_layout(["vehicle", "sensor_head"], ["single_target"], [0], [0],
                                 readback_ids=["single_target"])
        self.assertEqual(self.layout.length, len(fields))
        self.assertEqual(fields[self.layout.planar_offset], "sumo_vehicle0_x_m")
        self.assertEqual(len(self.row(0.0)), len(fields))

    def test_values_carry_the_truth_row(self):
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(receiver.close)
        receiver.bind(("127.0.0.1", 0))
        sender = TruthStreamSender(self.layout, target_descriptors(self.records), Eot1TelemetryProtocol(),
                                   "127.0.0.1", receiver.getsockname()[1])
        values = sender.values(self.row(0.016), self.states)
        sender.close()
        np.testing.assert_allclose(quaternion_matrix(values.sensor_head.rotation_xyzw), self.head_r, atol=1e-12)
        self.assertEqual(values.sensor_head.translation_m, (0.1, 0.2, 0.9))
        fleet, car, walker = values.targets
        self.assertEqual((fleet.target_id, fleet.position_m, fleet.yaw_pitch_bank_rad, fleet.velocity_m_s),
                         ("single_target", (5.0, 6.0, 7.0), (0.3, -0.1, 0.2), (1.0, -1.0, 0.5)))
        self.assertEqual((fleet.box_centre_m, fleet.box_half_size_m), ((0.0, 0.0, 0.0), (0.2, 0.2, 0.1)))
        self.assertEqual((car.target_class, car.velocity_m_s, car.box_centre_m), ("traffic", None, None))
        self.assertAlmostEqual(car.yaw_pitch_bank_rad[0], 0.7, places=12)
        self.assertEqual(walker.box_centre_m, (0.0, 0.0, 0.9))

    def test_worker_sends_every_row_and_counts_gaps_as_drops(self):
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(receiver.close)
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(2.0)
        sender = TruthStreamSender(self.layout, target_descriptors(self.records), Eot1TelemetryProtocol(),
                                   "127.0.0.1", receiver.getsockname()[1])
        for step in (0, 1, 2, 5, 6):        # steps 3 and 4 never reached the worker
            sender.offer(self.row(step * 0.008), self.states)
        received = [Eot1TelemetryProtocol().decode(receiver.recv(2048), "scene_truth") for _ in range(5)]
        stats = sender.close()
        self.assertEqual([r.seq for r in received], [0, 1, 2, 5, 6])
        self.assertEqual([r.sim_time_ns for r in received], [0, 8_000_000, 16_000_000, 40_000_000, 48_000_000])
        self.assertEqual((stats["rows_sent"], stats["datagrams_sent"], stats["dropped"], stats["error"]),
                         (5, 5, 2, None))

    def test_quaternion_round_trip_on_every_branch(self):
        for yaw, pitch, bank in ((0.1, 0.2, 0.3), (3.0, 0.1, 0.0), (0.0, 3.0, 0.1), (1.5, 0.0, 3.1),
                                 (math.pi, 0.0, 0.0), (0.0, 0.0, math.pi)):
            r = ypr_matrix(np.array(yaw), np.array(pitch), np.array(bank))
            q = matrix_quaternion(tuple(r.ravel()))
            self.assertGreaterEqual(q[3], 0.0)
            np.testing.assert_allclose(quaternion_matrix(q), r, atol=1e-12)


def network(protocol: str = "eot1", *, enabled: bool = False, entry: bool = True, port: int = 5716):
    telemetry = {"scene_truth": Endpoint("127.0.0.1", port)} if entry else {}
    return SimpleNamespace(protocol=protocol, telemetry=telemetry,
                           telemetry_enabled=frozenset({"scene_truth"} if enabled and entry else ()))


class StartRuleTests(unittest.TestCase):
    def test_off_by_default_and_never_enabled_by_config_alone(self):
        self.assertIsNone(check_scene_truth(network(), False))
        with self.assertRaisesRegex(ValueError, "only with run_example.py --truth-stream"):
            check_scene_truth(network(enabled=True), False)

    def test_flag_needs_the_entry_a_free_port_and_a_protocol_that_sends_it(self):
        with self.assertRaisesRegex(ValueError, "needs network.outbound.telemetry.vehicle.scene_truth"):
            check_scene_truth(network(entry=False), True)
        busy = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(busy.close)
        busy.bind(("127.0.0.1", 0))
        with self.assertRaisesRegex(ValueError, "Cannot bind"):
            check_scene_truth(network(port=busy.getsockname()[1]), True)
        free = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        free.bind(("127.0.0.1", 0))
        port = free.getsockname()[1]
        free.close()
        with self.assertRaisesRegex(ValueError, "transmits no scene_truth"):
            check_scene_truth(network("example_compact", port=port), True)
        self.assertEqual(check_scene_truth(network(port=port), True),
                         {"host": "127.0.0.1", "port": port, "protocol": "eot1"})

    def test_shipped_config_has_the_entry_off_on_its_own_port(self):
        from eo_acquisition.config_loader import load_acquisition_config
        from eo_network.config import load_network_config
        config = load_network_config(ROOT, load_acquisition_config(ROOT).cameras)
        self.assertEqual(config.telemetry["scene_truth"].port, 5716)
        self.assertNotIn("scene_truth", config.telemetry_enabled)
        self.assertEqual(tuple(CompactTelemetryProtocol().encode(
            record(proto.SceneTruthValues(None, None, ())))), ())

    def test_the_tower_never_consumes_truth(self):
        """No tower-side module names the stream: only the scene sends it, only the oracle reads it."""
        tower_side = [ROOT / "src/eo_network/senders.py", ROOT / "src/eo_runtime/controllers/network.py",
                      *sorted((ROOT / "src/eo_tracking").glob("*.py")),
                      *sorted((ROOT / "src/eo_operator").glob("*.py")),
                      *sorted((ROOT / "src/eo_gimbal_control").glob("*.py"))]
        tower_side += sorted((ROOT / "src/eo_runtime/controllers").glob("tower*.py"))
        for path in tower_side:
            text = path.read_text(encoding="utf-8")
            with self.subTest(path=path.name):
                self.assertNotIn("KIND_SCENE_TRUTH", text)
                self.assertNotIn("truth_stream", text)
                self.assertNotIn("SceneTruth", text)


if __name__ == "__main__":
    unittest.main()
