"""Tower copies: a second tower on the vehicle with its own devices, frames, ports and streams.

The layout under test is the dual-tower example (tests/data/dual_tower_layout.yaml):
tower_a carries cam1 and cam2 in port block 0, tower_b carries cam3 in block 1.
"""
from __future__ import annotations

import math
import re
import shutil
import sys
import tempfile
import types
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root  # noqa: E402
set_project_root(ROOT)

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.config_loader import (  # noqa: E402
    ConfigError, carried_cameras, load_acquisition_config, load_layout, load_tower_acquisitions)
from eo_acquisition.diagnostics import DiagnosticLog  # noqa: E402
from eo_acquisition.producers import build_native_producers, with_stream_prefix  # noqa: E402
from eo_acquisition.samples import ImuSample, PanTiltState, Provenance, SampleMeta  # noqa: E402
from eo_gimbal_control.config import load_control_config  # noqa: E402
from eo_network.config import TOWER_TELEMETRY_STREAMS, load_network_config, port_table  # noqa: E402
from eo_network.protocol import load_command_protocol  # noqa: E402
from eo_network.protocols.eot1 import Eot1TelemetryProtocol  # noqa: E402
from eo_network.senders import build_network_outputs  # noqa: E402
from eo_operator.config import load_operator_config  # noqa: E402
from eo_operator.protocol import OperatorRequest  # noqa: E402
from eo_pipeline.config import for_towers, load_pipeline_config  # noqa: E402
from eo_runtime import geometry, placement  # noqa: E402
from eo_runtime.controllers.tower_runtime import TowerRuntime  # noqa: E402
from eo_tracking.config import load_tracking_config  # noqa: E402

from test_network import RecordingDatagramSender, RecordingVideoSender  # noqa: E402
from test_tower_runtime import Backend, Registry  # noqa: E402

DUAL_LAYOUT = ROOT / "tests/data/dual_tower_layout.yaml"
STACKED_LAYOUT = ROOT / "tests/data/stacked_tower_layout.yaml"
RIDING_LAYOUT = ROOT / "tests/data/riding_tower_layout.yaml"


def dual_root(test: unittest.TestCase, layout: Path = DUAL_LAYOUT) -> Path:
    """A disposable copy of config/ whose towers are `layout`'s (default: the dual example's)."""
    directory = Path(tempfile.mkdtemp())
    test.addCleanup(shutil.rmtree, directory)
    shutil.copytree(ROOT / "config", directory / "config")
    path = directory / "config/towers.yaml"
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    document["towers"] = yaml.safe_load(layout.read_text(encoding="utf-8"))["towers"]
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return directory


def launch_world(test: unittest.TestCase, root: Path, text: str | None = None) -> str:
    """worlds/single_drone.wbt (or `text`) after the launcher wrote `root`'s layout into it."""
    directory = Path(tempfile.mkdtemp())
    test.addCleanup(shutil.rmtree, directory)
    world = directory / "single_drone.wbt"
    world.write_text(text or (ROOT / "worlds/single_drone.wbt").read_text(encoding="utf-8"), encoding="utf-8")
    geometry.apply_vehicle_layout(world, root)
    return world.read_text(encoding="utf-8")


class LayoutAndConfigTests(unittest.TestCase):
    def test_each_tower_has_its_cameras_prefix_and_block(self):
        root = dual_root(self)
        layout = load_layout(root)
        self.assertEqual([(t.name, t.cameras, t.port_block, t.device_prefix) for t in layout.towers],
                         [("tower_a", ("cam1", "cam2"), 0, ""), ("tower_b", ("cam3",), 1, "tower_b/")])
        acquisitions = load_tower_acquisitions(root)
        self.assertEqual({name: list(a.cameras) for name, a in acquisitions.items()},
                         {"tower_a": ["cam1", "cam2"], "tower_b": ["cam3"]})
        self.assertEqual(list(carried_cameras(acquisitions)), ["cam1", "cam2", "cam3"])
        for name, acquisition in acquisitions.items():
            load_control_config(root, acquisition, name)
        with self.assertRaisesRegex(ConfigError, "exactly one tower, found 2"):
            load_acquisition_config(root)

    def test_port_block_one_shifts_every_tower_port(self):
        root = dual_root(self)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        ports = port_table(network, (0, 1), load_operator_config(root).port)
        self.assertEqual({name: e.port for name, e in ports[0].telemetry.items()},
                         {"payload_imu": 5710, "lrf_range": 5712, "pan_tilt_state": 5713, "gimbal_state": 5714})
        self.assertEqual({name: e.port for name, e in ports[1].telemetry.items()},
                         {"payload_imu": 6710, "lrf_range": 6712, "pan_tilt_state": 6713, "gimbal_state": 6714})
        self.assertEqual((ports[1].command_port, ports[1].operator_port), (6820, 6800))
        # Cameras never shift: cam3 keeps its ports on tower_b.
        self.assertEqual((network.video["cam3"].endpoint.port, network.video["cam3"].metadata_endpoint.port),
                         (5604, 5605))


class GeometryAndWorldTests(unittest.TestCase):
    def test_frames_carry_the_tower_prefix(self):
        frames = {f.name: f for f in geometry.load_tower_geometry(dual_root(self)).frames}
        self.assertEqual(frames["tower_b/tower_base"].parent, "vehicle")
        self.assertEqual(frames["tower_b/tower_base"].translation_m, (0.0, -0.24, 0.28))
        self.assertEqual(frames["tower_base"].translation_m, (0.0, 0.24, 0.28))
        self.assertEqual(frames["tower_b/cam3"].parent, "tower_b/sensor_head")
        self.assertEqual(frames["cam1"].parent, "sensor_head")
        self.assertNotIn("cam3", frames)
        self.assertNotIn("tower_b/cam1", frames)
        self.assertEqual(sum(name == "vehicle_imu" for name in frames), 1)

    def test_the_launcher_adds_a_copy_of_the_worlds_tower(self):
        root = dual_root(self)
        text = launch_world(self, root)
        towers = geometry._world_towers(text, Path("dual.wbt"))
        self.assertEqual(list(towers), ["tower_a", "tower_b"])
        self.assertEqual(len(re.findall(r"\bDEF EO_SENSOR_TOWER EoSensorTower\b", text)), 1)
        self.assertEqual(len(re.findall(r"\bDEF EO_SENSOR_TOWER_TOWER_B EoSensorTower\b", text)), 1)
        configured = geometry.tower_proto_fields(root)
        for name, (start, end) in towers.items():
            fields = geometry._node_fields(text, start, end)
            with self.subTest(tower=name):
                for field, value in configured[name].items():
                    self.assertEqual(fields[field], value, field)
                # The world-set fields of the shipped node are copied.
                self.assertEqual(fields["panMinStopRad"], "0")
                self.assertEqual(fields["cameraAntiAliasing"], "TRUE")
        tower_b = geometry._node_fields(text, *towers["tower_b"])
        self.assertEqual((tower_b["towerName"], tower_b["devicePrefix"]), ('"tower_b"', '"tower_b/"'))
        self.assertEqual((tower_b["cam1Present"], tower_b["cam2Present"], tower_b["cam3Present"]),
                         ("FALSE", "FALSE", "TRUE"))

    def test_the_default_layout_adds_no_tower(self):
        self.assertNotIn("EO_SENSOR_TOWER_", launch_world(self, ROOT))

    def test_a_world_without_the_first_tower_or_with_an_unknown_tower_is_refused(self):
        root = dual_root(self)
        shipped = (ROOT / "worlds/single_drone.wbt").read_text(encoding="utf-8")
        with self.assertRaisesRegex(geometry.GeometryConfigError, "first tower is 'tower_a'"):
            launch_world(self, root, shipped.replace('towerName "tower_a"', 'towerName "tower_b"'))
        extra = shipped.replace("DEF EO_SENSOR_TOWER EoSensorTower {",
                                'EoSensorTower { towerName "tower_c" }\n    DEF EO_SENSOR_TOWER EoSensorTower {')
        with self.assertRaisesRegex(geometry.GeometryConfigError, r"EoSensorTower \['tower_c'\] is not in"):
            launch_world(self, root, extra)

    def test_scene_geometry_check_covers_every_tower(self):
        root = dual_root(self)
        configured = geometry.tower_proto_fields(root)

        def reader(fields, kinds):
            return lambda name, kind: geometry._parse(kinds[name], fields[name])
        imu = reader(geometry.vehicle_imu_proto_fields(root), geometry.VEHICLE_IMU_FIELD_KINDS)
        towers = {name: reader(fields, geometry.TOWER_FIELD_KINDS) for name, fields in configured.items()}
        self.assertEqual(geometry.geometry_mismatches(root, towers, imu), [])
        moved = dict(configured["tower_b"], translation="0 -0.2 0.28")
        towers["tower_b"] = reader(moved, geometry.TOWER_FIELD_KINDS)
        self.assertEqual(len(geometry.geometry_mismatches(root, towers, imu)), 1)
        del towers["tower_b"]
        self.assertIn("tower 'tower_b' of config/towers.yaml is not in the scene",
                      geometry.geometry_mismatches(root, towers, imu))

    def test_tower_defs(self):
        self.assertEqual(geometry.tower_def(0, "tower_a"), "EO_SENSOR_TOWER")
        self.assertEqual(geometry.tower_def(1, "tower_b"), "EO_SENSOR_TOWER_TOWER_B")


class StreamTests(unittest.TestCase):
    def test_tower_stream_keys(self):
        self.assertEqual(dt.tower_stream(dt.STREAM_PAYLOAD_IMU, ""), "payload_imu")
        self.assertEqual(dt.tower_stream(dt.STREAM_PAYLOAD_IMU, "tower_b/"), "tower_b/payload_imu")
        self.assertEqual(dt.tower_stream("cam3", "tower_b/"), "cam3")

    def test_a_copied_towers_producers_are_prefixed(self):
        acquisition = load_tower_acquisitions(dual_root(self))["tower_b"]
        log = DiagnosticLog("test", echo=False)
        class TowerSlice(Registry):
            def has(self, name): return name in self.devices
        producers = with_stream_prefix(build_native_producers(TowerSlice(acquisition), acquisition, log),
                                       "tower_b/")
        self.assertEqual([p.stream for p in producers.producers],
                         ["cam3", "tower_b/payload_imu", "tower_b/lrf_range", "tower_b/pan_tilt_state"])

    def test_queues_for_copied_towers(self):
        config = for_towers(load_pipeline_config(ROOT), ["tower_b/"], TOWER_TELEMETRY_STREAMS)
        for stream in TOWER_TELEMETRY_STREAMS:
            self.assertEqual(config.queues[f"tower_b/{stream}"], config.queues[stream])

    def test_copied_tower_senders_use_shifted_ports_and_plain_wire_names(self):
        root = dual_root(self)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        ports = port_table(network, (0, 1), 5800)
        opened = {}

        class FakeBackend:
            def open_video_sender(self, config):
                return RecordingVideoSender()

            def open_datagram_sender(self, host, port):
                opened[port] = RecordingDatagramSender()
                return opened[port]
        outputs = build_network_outputs(FakeBackend(), network, {name: 1.0 for name in network.video},
                                        DiagnosticLog("test", echo=False), Eot1TelemetryProtocol(),
                                        tower_telemetry={"tower_b/": ports[1].telemetry})
        for stream in TOWER_TELEMETRY_STREAMS:
            self.assertIn(stream, outputs.telemetry_senders)
            self.assertIn(f"tower_b/{stream}", outputs.telemetry_senders)
        sample = ImuSample(SampleMeta("tower_b/payload_imu", 3, 0.008, Provenance.NATIVE),
                           (0.0, 0.0, 0.1), (0.0, 0.0, 0.2), (0.0, 0.0, 9.81))
        outputs.telemetry_senders["tower_b/payload_imu"].consume(sample)
        outputs.telemetry_senders["tower_b/gimbal_state"]  # opened on 6714
        (payload,) = opened[6710].datagrams
        self.assertEqual(opened[5710].datagrams, [])
        record = Eot1TelemetryProtocol().decode(payload, "payload_imu")
        self.assertEqual((record.stream, record.seq), ("payload_imu", 3))
        self.assertIn(6714, opened)

    def test_vehicle_streams_are_copied_to_every_towers_port_block(self):
        root = dual_root(self)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        ports = port_table(network, (0, 1), 5800)
        self.assertEqual({name: e.port for name, e in ports[0].vehicle.items()},
                         {"vehicle_imu": 5711, "sensor_geometry": 5715})
        self.assertEqual({name: e.port for name, e in ports[1].vehicle.items()},
                         {"vehicle_imu": 6711, "sensor_geometry": 6715})
        opened = {}

        class FakeBackend:
            def open_video_sender(self, config):
                return RecordingVideoSender()

            def open_datagram_sender(self, host, port):
                opened[port] = RecordingDatagramSender()
                return opened[port]
        outputs = build_network_outputs(FakeBackend(), network, {name: 1.0 for name in network.video},
                                        DiagnosticLog("test", echo=False), Eot1TelemetryProtocol(),
                                        tower_telemetry={"tower_b/": ports[1].telemetry},
                                        vehicle_copies=[ports[1].vehicle])
        self.assertNotIn("tower_b/vehicle_imu", outputs.telemetry_senders)   # one queue, one encode
        sample = ImuSample(SampleMeta("vehicle_imu", 5, 0.008, Provenance.NATIVE),
                           (0.0, 0.0, 0.1), (0.0, 0.0, 0.2), (0.0, 0.0, 9.81))
        outputs.telemetry_senders["vehicle_imu"].consume(sample)
        self.assertEqual(len(opened[5711].datagrams), 1)
        self.assertEqual(opened[6711].datagrams, opened[5711].datagrams)
        self.assertEqual(outputs.telemetry_senders["vehicle_imu"].sender.stats().packets, 2)
        self.assertIn(6715, opened)

    def test_a_vehicle_stream_copy_must_have_a_free_port(self):
        root = dual_root(self)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        network = replace(network, port_block_step=105)   # block 1 geometry copy = 5715 + 105 = 5820
        with self.assertRaisesRegex(Exception, "port 5820 is assigned to both .*sensor_geometry copy"):
            port_table(network, (0, 1), 5800)


class GeometryTreeTests(unittest.TestCase):
    """Each port block publishes its own tower's tree; three towers' full tree is over the MTU."""

    # IPv4 + UDP headers in the 1500-byte path MTU (network.transport.path_mtu_bytes).
    MAX_DATAGRAM = 1500 - 28

    def tri_root(self):
        dual = yaml.safe_load(DUAL_LAYOUT.read_text(encoding="utf-8"))["towers"]
        towers = {
            "tower_a": {**dual["tower_a"], "cameras": ["cam1"],
                        "mount": {**dual["tower_a"]["mount"], "translation_m": [0.0, 0.48, 0.28]}},
            "tower_b": {**dual["tower_a"], "cameras": ["cam2"], "port_block": 1,
                        "mount": {**dual["tower_a"]["mount"], "translation_m": [0.0, 0.0, 0.28]}},
            "tower_c": {**dual["tower_b"], "cameras": ["cam3"], "port_block": 2,
                        "mount": {**dual["tower_b"]["mount"], "translation_m": [0.0, -0.48, 0.28]}}}
        path = Path(tempfile.mkdtemp()) / "tri.yaml"
        self.addCleanup(shutil.rmtree, path.parent)
        path.write_text(yaml.safe_dump({"towers": towers}), encoding="utf-8")
        return dual_root(self, path)

    def datagram(self, values):
        from eo_network import protocol as proto
        record = proto.TelemetryRecord(kind=proto.KIND_SENSOR_GEOMETRY, stream="sensor_geometry", seq=1,
                                       sim_time_ns=0, rtp_timestamp=0, values=values)
        (datagram,) = Eot1TelemetryProtocol().encode(record)
        return datagram.payload

    def test_one_tower_publishes_the_full_tree_unchanged(self):
        full = geometry.load_tower_geometry(ROOT)
        self.assertEqual(geometry.tower_geometries(ROOT), {"tower_a": full})

    def test_each_tower_publishes_its_frames_and_the_vehicle_frames(self):
        trees = geometry.tower_geometries(dual_root(self))
        names = {tower: [frame.name for frame in tree.frames] for tower, tree in trees.items()}
        self.assertIn("vehicle_imu", names["tower_a"])
        self.assertIn("vehicle_imu", names["tower_b"])
        self.assertIn("cam1", names["tower_a"])
        self.assertFalse(any(name.startswith("tower_b/") for name in names["tower_a"]))
        self.assertEqual(sorted(n for n in names["tower_b"] if n != "vehicle_imu"),
                         sorted(f"tower_b/{n}" for n in ("tower_base", "pan", "tilt", "sensor_head", "cam3",
                                                          "payload_imu", "lrf_range")))
        self.assertNotEqual(trees["tower_a"].version, trees["tower_b"].version)

    def test_a_riding_towers_tree_holds_its_carrying_chain(self):
        trees = geometry.tower_geometries(dual_root(self, RIDING_LAYOUT))
        names = {frame.name for frame in trees["tower_b"].frames}
        self.assertTrue({"tower_base", "pan", "tilt", "sensor_head"} <= names)    # tower_a's chain
        self.assertNotIn("cam1", names)
        parents = {frame.parent for frame in trees["tower_b"].frames}
        self.assertTrue(parents <= names | {"vehicle"})                         # a closed tree

    def test_three_towers_fit_one_datagram_per_block(self):
        root = self.tri_root()
        self.assertGreater(len(self.datagram(geometry.load_tower_geometry(root))), self.MAX_DATAGRAM)
        for tower, tree in geometry.tower_geometries(root).items():
            self.assertLessEqual(len(self.datagram(tree)), self.MAX_DATAGRAM, tower)

    def test_each_block_receives_its_towers_tree(self):
        from eo_network.senders import SensorGeometrySample
        root = dual_root(self)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        ports = port_table(network, (0, 1), 5800)
        opened = {}

        class FakeBackend:
            def open_video_sender(self, config):
                return RecordingVideoSender()

            def open_datagram_sender(self, host, port):
                opened[port] = RecordingDatagramSender()
                return opened[port]
        outputs = build_network_outputs(FakeBackend(), network, {name: 1.0 for name in network.video},
                                        DiagnosticLog("test", echo=False), Eot1TelemetryProtocol(),
                                        tower_telemetry={"tower_b/": ports[1].telemetry},
                                        vehicle_copies=[ports[1].vehicle])
        trees = geometry.tower_geometries(root)
        outputs.telemetry_senders["sensor_geometry"].consume(
            SensorGeometrySample(1.0, trees["tower_a"], (trees["tower_b"],)))
        decode = Eot1TelemetryProtocol().decode
        for port, tower in ((5715, "tower_a"), (6715, "tower_b")):
            (payload,) = opened[port].datagrams
            record = decode(payload, "sensor_geometry")
            self.assertEqual((record.seq, record.values.version), (1, trees[tower].version))


class CopiedTowerRuntimeTests(unittest.TestCase):
    def runtime(self, root, name):
        acquisition = load_tower_acquisitions(root)[name]
        control = load_control_config(root, acquisition, name)
        network = load_network_config(root, carried_cameras(load_tower_acquisitions(root)))
        spec = next(spec for spec in load_layout(root).towers if spec.name == name)
        ports = replace(port_table(network, (0, 1), 5800)[spec.port_block], operator_port=0)
        runtime = TowerRuntime(
            spec=spec, acquisition=acquisition, control=control, registry=Registry(acquisition),
            ports=ports, network=network, backend=Backend(), diagnostics=DiagnosticLog("test", echo=False),
            operator_config=load_operator_config(ROOT), operator_codec=None,
            tracking_config=load_tracking_config(ROOT), measurement_codec="eom2",
            command_protocol=load_command_protocol("eot1"), step_s=0.008)
        self.addCleanup(runtime.operator_source.close)
        outputs = types.SimpleNamespace(
            fov=types.SimpleNamespace(snapshot=runtime.initial_fov_rad, set=lambda *a: None),
            video_senders={}, telemetry_senders={})
        runtime.attach(outputs=outputs, pipeline=types.SimpleNamespace(queue_stats=dict, worker_stats=dict),
                       stats_interval_s=1.0, status_identity={})
        return runtime

    def test_a_copied_tower_steps_on_its_own_streams(self):
        root = dual_root(self)
        runtime = self.runtime(root, "tower_b")
        self.assertEqual((runtime.payload_stream, runtime.joint_stream, runtime.gimbal_state_stream),
                         ("tower_b/payload_imu", "tower_b/pan_tilt_state", "tower_b/gimbal_state"))
        self.assertEqual(runtime.label, " (tower_b)")
        self.assertEqual((self.runtime(root, "tower_a").command_source.stream, runtime.command_source.stream),
                         ("command_channel", "tower_b/command_channel"))
        meta = SampleMeta("tower_b/pan_tilt_state", 1, 0.008, Provenance.NATIVE)
        batch = []
        # Port block 0's joint state belongs to tower_a: tower_b ignores it.
        runtime.step(0.008, 0, {dt.STREAM_PAN_TILT: PanTiltState(meta, 0.0, 0.0)}, batch)
        self.assertEqual(batch, [])
        runtime.step(0.008, 0, {"tower_b/pan_tilt_state": PanTiltState(meta, 0.0, 0.0)}, batch)
        self.assertEqual([stream for stream, _ in batch], ["tower_b/gimbal_state"])

    def test_copied_tower_results_go_to_its_subdirectory(self):
        root = dual_root(self)
        first, copied = self.runtime(root, "tower_a"), self.runtime(root, "tower_b")
        run = Path("outputs/x/operator")
        self.assertEqual(first.results_dir(run), run)
        self.assertEqual(copied.results_dir(run), run / "tower_b")
        with tempfile.TemporaryDirectory() as tmp:
            copied.close_operator(copied.results_dir(Path(tmp)), 0.0)
            self.assertTrue((Path(tmp) / "tower_b/operator_summary.json").is_file())
            self.assertTrue((Path(tmp) / "tower_b/tracking_pid.json").is_file())

    def test_drive_is_refused_on_a_tower_that_does_not_drive_the_wheels(self):
        runtime = self.runtime(dual_root(self), "tower_b")
        runtime.operator.drive_refusal = "tower_b does not drive the wheels; send DRIVE to tower_a's OP1 port 5800"
        operator = runtime.operator
        operator.step(0.008, (0.0, 0.0), [OperatorRequest(1, "DRIVE", ("throttle", "1", "fine"))], [])
        self.assertEqual(operator.stats["rejected"], 1)
        self.assertIn("does not drive the wheels", operator.message)
        self.assertEqual(operator.drive["throttle"], (0.0, 0.0))


def moved(test: unittest.TestCase, **mounts) -> Path:
    """The dual layout with towers moved: tower name -> translation_m."""
    root = dual_root(test)
    path = root / "config/towers.yaml"
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    for name, translation in mounts.items():
        document["towers"][name]["mount"]["translation_m"] = translation
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return root


class PlacementTests(unittest.TestCase):
    def test_the_dual_example_and_the_single_tower_pass(self):
        self.assertEqual(placement.placement_problems(dual_root(self)), [])
        self.assertEqual(placement.placement_problems(ROOT), [])

    def test_heads_that_can_meet_are_refused(self):
        root = moved(self, tower_a=[0.0, 0.13, 0.28], tower_b=[0.0, -0.13, 0.28])
        problems = placement.placement_problems(root)
        self.assertTrue(any("tilt assembly and tower_b's tilt assembly overlap by 0.210 m" in p
                            for p in problems), problems)
        with self.assertRaisesRegex(ValueError, "can run into each other"):
            placement.check_placement(root)

    def test_different_heights_clear_the_heads(self):
        # tower_b raised so its base (z >= 0.93 m) clears the top of tower_a's head envelope (0.87 m).
        root = moved(self, tower_a=[0.0, 0.13, 0.28], tower_b=[0.0, -0.13, 0.95])
        self.assertEqual(placement.placement_problems(root), [])

    def test_a_camera_looking_across_another_tower_at_home_is_refused(self):
        root = moved(self, tower_a=[0.25, 0.0, 0.28], tower_b=[-0.25, 0.0, 0.28])
        problems = placement.placement_problems(root)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("cam3 on tower 'tower_b' sees tower 'tower_a'", problems[0])

    def test_box_and_cylinder_clearances(self):
        box = placement.Part("base", 0.0, 0.0, 0.0, 1.0, half_x=0.1, half_y=0.05)
        turned = placement.Part("base", 0.0, 0.0, 0.0, 1.0, half_x=0.1, half_y=0.05, yaw=math.pi / 2)
        circle = placement.Part("head", 0.3, 0.0, 0.0, 1.0, radius=0.1)
        self.assertAlmostEqual(box.gap(circle), 0.1)
        self.assertAlmostEqual(turned.gap(circle), 0.15)
        self.assertAlmostEqual(circle.gap(box), 0.1)
        other = placement.Part("base", 0.25, 0.0, 0.0, 1.0, half_x=0.1, half_y=0.05)
        self.assertAlmostEqual(box.gap(other), 0.05)
        self.assertLess(box.gap(replace(other, x=0.15)), 0)
        self.assertFalse(box.meets_in_z(replace(other, z_min=1.0, z_max=2.0)))


class VehiclePlacementTests(unittest.TestCase):
    """The towers against the Pioneer 3-AT (placement.VEHICLE_PARTS), also for one tower."""

    def single(self, translation: list[float], rotation: list[float] | None = None) -> Path:
        root = dual_root(self, ROOT / "config/towers.yaml")
        path = root / "config/towers.yaml"
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
        document["towers"]["tower_a"]["mount"]["translation_m"] = translation
        if rotation is not None:
            document["towers"]["tower_a"]["mount"]["rotation_axis_angle"] = rotation
        path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        return root

    def test_the_shipped_base_stands_in_the_deck_as_a_mount(self):
        layout = load_layout(ROOT)
        base = placement.tower_parts(layout, layout.towers[0], geometry.load_tower_geometry(ROOT).frames)[0]
        deck = next(part for part in placement.VEHICLE_PARTS if part.part == "front deck")
        self.assertTrue(base.meets_in_z(deck) and base.gap(deck) < 0)      # 15 mm into the deck
        self.assertEqual(placement.placement_problems(ROOT), [])
        # 1 cm lower, the base's top (0.29 m) no longer covers the antennas (0.292 m).
        problems = placement.placement_problems(self.single([0.0, 0.0, 0.27]))
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("tower 'tower_a' is sunk into the vehicle: its base's top (z = 0.290 m) is not above "
                      "the vehicle's left antenna", problems[0])

    def test_a_tower_sunk_into_the_vehicle_is_refused(self):
        problems = placement.placement_problems(self.single([0.0, 0.0, 0.20]))
        self.assertEqual(len(problems), 2, problems)
        self.assertIn("its base's top (z = 0.220 m) is not above the vehicle's body (top z = 0.273 m)", problems[0])
        self.assertIn("tower 'tower_a' can hit the vehicle: its mast and the vehicle's body", problems[1])
        with self.assertRaisesRegex(ValueError, "sunk into the vehicle"):
            placement.check_placement(self.single([0.0, 0.0, 0.20]))

    def test_a_head_that_can_swing_into_the_vehicle_is_refused(self):
        # Beside the vehicle on the ground: the tilt sweep (0.235 m) reaches over the front deck.
        problems = placement.placement_problems(self.single([0.0, 0.40, 0.0]))
        self.assertEqual(problems, [
            "tower 'tower_a' can hit the vehicle: its tilt assembly and the vehicle's front deck overlap by "
            "0.020 m (pan and tilt over their full range). Move it (config/towers.yaml towers.tower_a.mount."
            "translation_m) up or onto the deck."])
        self.assertEqual(placement.placement_problems(self.single([0.0, 0.50, 0.0])), [])   # clears the wheels too

    def test_a_camera_that_sees_the_vehicle_at_home_is_refused(self):
        # On the ground behind the vehicle, looking forward across it: the wide cameras see it
        # (cam1 90 deg, cam2 55 deg), the narrow one (cam3, 10 deg) does not.
        problems = placement.placement_problems(self.single([-0.55, 0.0, 0.02]))
        self.assertEqual([p.split(" at home")[0] for p in problems],
                         ["cam1 on tower 'tower_a' sees the vehicle's rear deck",
                          "cam2 on tower 'tower_a' sees the vehicle's body"])

    def test_a_lone_tilted_tower_is_checked_for_its_home_views_only(self):
        root = self.single([0.0, 0.0, 0.28], [1.0, 0.0, 0.0, 0.2])
        self.assertEqual(placement.placement_problems(root), [])
        layout = load_layout(root)
        with self.assertRaisesRegex(ValueError, "needs a vertical pan axis"):
            placement.tower_parts(layout, layout.towers[0], geometry.load_tower_geometry(root).frames)

    def test_the_view_cone_is_exact_near_the_camera(self):
        # A deck edge 0.06 m ahead and 0.39 m below is 81 deg off the axis: outside a 45 deg cone,
        # though inside the cone's 0.39 m spread where the axis passes over it.
        deck = placement.Part("deck", -0.13, 0.0, -0.002, 0.0, radius=0.19)
        ahead = placement.Part("mast", 1.0, 0.0, 0.3, 0.5, half_x=0.02, half_y=0.02)
        origin, forward = (0.0, 0.0, 0.39), (1.0, 0.0, 0.0)
        self.assertIsNone(placement._cone_hits(origin, forward, math.radians(45), [deck]))
        self.assertIs(placement._cone_hits(origin, forward, math.radians(45), [deck, ahead]), ahead)
        self.assertIs(placement._cone_hits(origin, (0.0, 0.0, -1.0), math.radians(10), [deck, ahead]), deck)


class ClientTests(unittest.TestCase):
    TRACKER = ROOT / "example_apps/tracker/config/tracker.yaml"

    def tracker_yaml(self, selected: int) -> Path:
        document = yaml.safe_load(self.TRACKER.read_text(encoding="utf-8"))
        document["tracker"]["ui"]["initial_selected_camera"] = selected
        directory = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, directory)
        path = directory / "tracker.yaml"
        path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        return path

    def test_a_client_follows_the_selected_towers_cameras_and_ports(self):
        sys.path.insert(0, str(ROOT / "example_apps"))
        from tracker.config import TrackerConfigError, load_config
        root = dual_root(self)
        first = load_config(self.TRACKER, root)
        self.assertEqual((first.tower, first.port_shift, first.command_port, first.payload_imu_port),
                         ("tower_a", 0, 5820, 5710))
        self.assertEqual([camera.name for camera in first.cameras], ["cam1", "cam2"])
        second = load_config(self.tracker_yaml(3), root, tower="tower_b")
        self.assertEqual((second.tower, second.port_shift, second.command_port, second.payload_imu_port),
                         ("tower_b", 1000, 6820, 6710))
        self.assertEqual([camera.name for camera in second.cameras], ["cam3"])
        self.assertEqual(second.metadata_ports, {3: 5605})
        with self.assertRaisesRegex(TrackerConfigError, "is 1, but tower_b carries cameras \\[3\\]"):
            load_config(self.TRACKER, root, tower="tower_b")
        with self.assertRaisesRegex(TrackerConfigError, "no tower 'tower_z'"):
            load_config(self.TRACKER, root, tower="tower_z")

    def test_the_stations_endpoints_follow_the_tower(self):
        sys.path.insert(0, str(ROOT / "example_apps"))
        from operator_station.telemetry_receiver import load_telemetry_endpoint
        # A tower stream and the tower's copy of each vehicle stream follow its port block.
        for channel, base in (("lrf_range", 5712), ("sensor_geometry", 5715), ("vehicle_imu", 5711)):
            self.assertEqual(load_telemetry_endpoint(ROOT, channel, 0).port, base)
            self.assertEqual(load_telemetry_endpoint(ROOT, channel, 1000).port, base + 1000)

    def test_the_station_draws_the_laser_from_its_towers_frames(self):
        import test_operator_station as tos
        moved = tos.moved_lrf(0.2)               # tower_b's LRF sits elsewhere than tower_a's
        names = {frame.name for frame in moved.frames}
        copied = tuple(replace(frame, name="tower_b/" + frame.name,
                               parent="tower_b/" + frame.parent if frame.parent in names else frame.parent)
                       for frame in moved.frames)
        both = replace(tos.GEOMETRY, frames=tos.GEOMETRY.frames + copied)

        def mark(config, geometry):
            session, _, _ = tos.make_session()
            station = tos.Station(tos.RecordingConsole(), session, config, algorithm="csrt",
                                  gyro_enabled=True, record=lambda row: None, note=lambda *_: None,
                                  lrf=tos.lrf(10.0), lrf_max_range_m=2000.0, lrf_stale_s=0.2,
                                  geometry=tos.geometry_receiver(geometry), clock=tos.Clock())
            session.fov_rad[station.selected] = math.radians(70)
            station.status = {"pan_deg": 12.0, "tilt_deg": -4.0}
            return station.laser_mark()

        expected, _ = mark(tos.CONFIG, moved)
        got, note = mark(replace(tos.CONFIG, frame_prefix="tower_b/"), both)
        self.assertEqual(note, "")
        self.assertEqual((round(got.u, 6), round(got.v, 6)), (round(expected.u, 6), round(expected.v, 6)))
        self.assertNotEqual(round(got.u, 3), round(mark(tos.CONFIG, both)[0].u, 3))
        self.assertEqual(mark(replace(tos.CONFIG, frame_prefix="tower_c/"), both),
                         (None, "geometry has no tower_c/cam1 or tower_c/lrf_range frame"))


class OracleTests(unittest.TestCase):
    def test_the_oracle_follows_the_tower_that_carries_its_camera(self):
        from unittest.mock import patch
        from eo_runtime import preflight
        root = dual_root(self)
        with patch.object(preflight, "require_free_endpoints"):
            first, copied = preflight.check_oracle(root, 1), preflight.check_oracle(root, 3)
        self.assertEqual((first["tower"], first["frame_prefix"], first["tracker"][1],
                          first["receive"]["scene_truth"][1]), ("tower_a", "", 5820, 5716))
        self.assertEqual((copied["tower"], copied["frame_prefix"], copied["tracker"][1],
                          copied["receive"]["scene_truth"][1], copied["receive"]["metadata"][1]),
                         ("tower_b", "tower_b/", 6820, 6716, 5605))
        self.assertEqual((first["receive"]["sensor_geometry"][1], copied["receive"]["sensor_geometry"][1]),
                         (5715, 6715))                     # each oracle on its tower's geometry copy

    def test_each_tower_gets_a_truth_copy_with_its_own_head(self):
        import socket
        import numpy as np
        from eo_debug.ground_truth import truth_values
        from eo_debug.truth_stream import RowLayout, TruthStreamSender, target_descriptors
        receivers = []
        for _ in range(2):
            receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.addCleanup(receiver.close)
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(2.0)
            receivers.append(receiver)
        layout = RowLayout(["vehicle", "sensor_head", "tower_b_sensor_head"], 0, 0, 0, 0.008)
        eye = tuple(np.eye(3).ravel())
        row = truth_values(0.016, [((0, 0, 0.2), eye), ((0.1, 0.24, 0.63), eye), ((0.1, -0.24, 0.63), eye)],
                           [], [], [], [])
        sender = TruthStreamSender(layout, target_descriptors([]), Eot1TelemetryProtocol(), "127.0.0.1",
                                   receivers[0].getsockname()[1],
                                   copies=[("tower_b_sensor_head", ("127.0.0.1", receivers[1].getsockname()[1]))])
        sender.offer(row, [])
        heads = [Eot1TelemetryProtocol().decode(r.recv(2048), "scene_truth").values.sensor_head.translation_m
                 for r in receivers]
        stats = sender.close()
        self.assertEqual(heads, [(0.1, 0.24, 0.63), (0.1, -0.24, 0.63)])
        self.assertEqual((stats["rows_sent"], stats["datagrams_sent"]), (1, 2))
        with self.assertRaisesRegex(ValueError, "no tower_c_sensor_head pose"):
            TruthStreamSender(layout, target_descriptors([]), Eot1TelemetryProtocol(), "127.0.0.1", 9,
                              copies=[("tower_c_sensor_head", ("127.0.0.1", 9))]).close()

    def test_the_launcher_checks_every_truth_copy_port(self):
        from unittest.mock import patch
        from eo_runtime import preflight
        network = load_network_config(ROOT)
        copy = port_table(network, (0, 1), 5800)[1].scene_truth
        with patch.object(preflight, "require_free_endpoints") as free:
            checked = preflight.check_scene_truth(network, True, (copy,))
        free.assert_called_once_with([("127.0.0.1", 5716), ("127.0.0.1", 6716)])
        self.assertEqual(checked["copy_ports"], [6716])
        with patch.object(preflight, "require_free_endpoints"):
            self.assertNotIn("copy_ports", preflight.check_scene_truth(network, True))

    def test_the_truth_copy_ports_are_claimed(self):
        network = load_network_config(ROOT)
        table = port_table(network, (0, 1), 5800)
        self.assertEqual(table[1].scene_truth.port, 6716)
        self.assertEqual(table[0].scene_truth.port, 5716)


class AnalysisTests(unittest.TestCase):
    """A two-tower recording built from two synthetic runs: tower_a from one with a
    steady offset, tower_b from a clean one, so reading the wrong tower shows."""

    def test_each_tower_is_analysed_from_its_own_recording_frames_and_truth(self):
        import csv
        import json
        from synthetic_tracking_run import build_run, with_faults
        from eo_debug.analysis import pipeline
        from eo_debug.analysis.load import recorded_towers
        tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, tmp, ignore_errors=True)
        offset = build_run(tmp / "offset", with_faults(duration_s=30.0, bias_px=(10.0, 0.0)))
        clean = build_run(tmp / "clean", with_faults(duration_s=30.0))
        dual = tmp / "dual"
        shutil.copytree(offset, dual)
        copied = dual / "operator" / "tower_b" / "tracking_debug"
        shutil.copytree(clean / "operator" / "tracking_debug", copied)
        shutil.copy(clean / "operator" / "operator_summary.json", copied.parent)
        recording = json.loads((copied / "run.json").read_text(encoding="utf-8"))
        frames = recording["sensor_geometry"]["frames"]
        names = {frame["name"] for frame in frames}
        recording["sensor_geometry"]["frames"] = frames + [
            {**frame, "name": "tower_b/" + frame["name"],
             "parent": "tower_b/" + frame["parent"] if frame["parent"] in names else frame["parent"]}
            for frame in frames]
        recording.update(tower="tower_b", frame_prefix="tower_b/", truth_head="tower_b_sensor_head")
        (copied / "run.json").write_text(json.dumps(recording), encoding="utf-8")
        with (offset / "ground_truth.csv").open(newline="", encoding="utf-8") as a, \
                (clean / "ground_truth.csv").open(newline="", encoding="utf-8") as b:
            rows_a, rows_b = list(csv.reader(a)), list(csv.reader(b))
        head = [i for i, name in enumerate(rows_b[0]) if name.startswith("sensor_head_")]
        with (dual / "ground_truth.csv").open("w", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow(rows_a[0] + ["tower_b_" + rows_b[0][i] for i in head])
            for ra, rb in zip(rows_a[1:], rows_b[1:]):
                writer.writerow(ra + [rb[i] for i in head])

        def ids(document):
            return sorted(finding["id"] for finding in document["findings"])
        self.assertEqual(list(recorded_towers(dual)), ["tower_a", "tower_b"])
        first = pipeline.analyse(dual, html=False)
        second = pipeline.analyse(dual, tower="tower_b", html=False)
        self.assertIn("outcome.steady_offset", ids(first))
        self.assertEqual(ids(first), ids(pipeline.analyse(offset, html=False)))
        self.assertEqual(ids(second), ids(pipeline.analyse(clean, html=False)))
        self.assertNotIn("outcome.steady_offset", ids(second))
        self.assertEqual(second["run"]["tower"], "tower_b")
        self.assertTrue((dual / "tracking_analysis_tower_b" / "findings.json").is_file())
        self.assertTrue((dual / "tracking_analysis" / "findings.json").is_file())
        with self.assertRaisesRegex(pipeline.RunRefused, "no tracking recording for tower 'tower_c'"):
            pipeline.analyse(dual, tower="tower_c", html=False)

    def test_a_copied_towers_rejections_are_its_own(self):
        from eo_debug.analysis.load import _rejected
        directory = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, directory)
        path = directory / "diagnostics.csv"
        path.write_text("sim_time_s,stream,event,seq,detail\n"
                        "0.0,command_channel,network_command_rejected,,bad_crc: x\n"
                        "0.0,tower_b/command_channel,network_command_rejected,,bad_magic: y\n", encoding="utf-8")
        self.assertEqual(dict(_rejected(path)[0]), {"bad_crc": 1})
        self.assertEqual(dict(_rejected(path, "tower_b/command_channel")[0]), {"bad_magic": 1})


class ToolTests(unittest.TestCase):
    def test_the_monitor_listens_to_every_towers_streams(self):
        from unittest.mock import patch
        import eo_cli.eo_net_monitor as monitor
        with patch.object(monitor, "PROJECT_ROOT", dual_root(self)):
            endpoints, _ = monitor.load_endpoints()
        self.assertEqual(endpoints["payload_imu"][1], 5710)
        self.assertEqual(endpoints["tower_b/payload_imu"][1], 6710)
        self.assertEqual(endpoints["tower_b/lrf_range"][1], 6712)
        self.assertEqual(endpoints["cam3_metadata"][1], 5605)
        self.assertEqual(endpoints["tower_b/vehicle_imu"][1], 6711)       # the tower's copies
        self.assertEqual(endpoints["tower_b/sensor_geometry"][1], 6715)
        self.assertEqual(monitor.nominal_period_ns("tower_b/lrf_range"), monitor.nominal_period_ns("lrf_range"))

    def test_the_tracking_smoke_uses_the_tower_that_carries_camera_3(self):
        from tools.validation import run_tracking_smoke as smoke
        root = dual_root(self)
        tower, shift = smoke.camera_tower(root)
        self.assertEqual((tower.name, shift), ("tower_b", 1000))
        single, copied = smoke.aim_plan(), smoke.aim_plan(root, tower.frame_prefix)
        # tower_b's camera 3 sits 0.24 m further right, so the +y turn point is further left.
        self.assertGreater(copied["pan_deg"], single["pan_deg"])
        self.assertAlmostEqual(copied["elevation_deg"], single["elevation_deg"], delta=0.1)

    def test_a_tool_uses_the_tower_that_carries_its_cameras(self):
        from eo_acquisition.config_loader import ConfigError, camera_tower, require_cameras
        root = dual_root(self)
        require_cameras(root, ["cam1", "cam3"], "a script")
        self.assertEqual(camera_tower(root, ["cam1"], "a script").name, "tower_a")
        self.assertEqual(camera_tower(root, ["cam3"], "a script").name, "tower_b")
        with self.assertRaisesRegex(ConfigError, "cam1, cam3 on one tower.*tower_a carries cam1, cam2; "
                                                 "tower_b carries cam3"):
            camera_tower(root, ["cam1", "cam3"], "check_truth_alignment.py")


def cameras_on_tower_b(test: unittest.TestCase) -> Path:
    """The dual layout with cam1 and cam3 on tower_b (port block 1) and cam2 on tower_a."""
    root = dual_root(test)
    path = root / "config/towers.yaml"
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    document["towers"]["tower_a"]["cameras"] = ["cam2"]
    document["towers"]["tower_b"]["cameras"] = ["cam1", "cam3"]
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return root


class ValidationToolTests(unittest.TestCase):
    """The validation tools measure on the tower that carries their cameras."""

    def test_the_control_probe_uses_its_towers_ports(self):
        from tools.validation import probe_moving_cars_control as probe
        first, copied = probe.endpoints(0), probe.endpoints(1)
        self.assertEqual((first["operator"][1], first["tracker"][1], first["gimbal_state"][1]), (5800, 5820, 5714))
        self.assertEqual((copied["operator"][1], copied["tracker"][1], copied["gimbal_state"][1]),
                         (6800, 6820, 6714))
        self.assertEqual(copied["cam1_metadata"], first["cam1_metadata"])      # cameras keep their ports

    def test_the_debugger_matrix_runs_on_camera_1s_tower(self):
        from tools.validation import validate_tracking_debugger as matrix
        self.assertEqual(matrix.camera1_tower(), matrix.Tower())
        tower = matrix.camera1_tower(cameras_on_tower_b(self))
        self.assertEqual((tower.name, tower.first, tower.shift, tower.operator_port), ("tower_b", False, 1000, 6800))
        self.assertEqual(tower.started_line, "[operator] tower_b: OP1 manual on")

    def test_the_truth_alignment_check_measures_on_cameras_1_and_3s_tower(self):
        from tools.validation import check_truth_alignment as align
        root = cameras_on_tower_b(self)
        tower = align.Tower.from_layout(root)
        self.assertEqual((tower.name, tower.first, tower.frame_prefix, tower.owned_ports),
                         ("tower_b", False, "tower_b/", (6800, 6820)))
        self.assertEqual(tower.truth_head, "tower_b_sensor_head")
        self.assertEqual(tower.steps, "operator/tower_b/tracking_debug/steps.csv")
        directory = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, directory)
        (directory / "tower.json").write_text(tower.to_json(), encoding="utf-8")
        self.assertEqual(vars(align.Tower.from_json(directory / "tower.json")), vars(tower))
        self.assertEqual(vars(align.Tower.from_json(directory / "missing.json")), vars(align.Tower()))
        # The first tower keeps its aim (from 0.9 m above the vehicle origin); tower_b aims from its
        # own camera 3, 0.28 m right of the centre line, so it pans one degree further left.
        aim = lambda plan: [sum(1 for t, a, _ in plan if a == axis and t < 30) for axis in ("pan", "tilt")]
        self.assertEqual(aim(align.nudge_plan()), [19, 16])
        self.assertEqual(aim(align.nudge_plan(tower.frame_prefix, root)), [20, 16])
        np.testing.assert_allclose(align.camera_mount(3, "tower_b/", root), align.camera_mount(3, "", ROOT))
        np.testing.assert_allclose(align.base_rotation("tower_b/", root), np.eye(3), atol=1e-12)

    def test_head_angles_are_taken_from_the_towers_base(self):
        from tools.validation import check_truth_alignment as align
        yaw = 0.3
        base = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        pan = 0.2
        head = base @ np.array([[math.cos(pan), -math.sin(pan), 0], [math.sin(pan), math.cos(pan), 0], [0, 0, 1]])
        matrices = {"vehicle": np.eye(3), "h": head}
        got = align.head_angles({}, lambda row, label: matrices[label], "h", base)
        self.assertAlmostEqual(got[0], pan)
        self.assertAlmostEqual(got[1], 0.0)

    def test_trace_comparison_covers_every_tower(self):
        from tools.validation import score_run_baseline as score
        runs = []
        for name, value in (("a", "0.1"), ("b", "0.2")):
            run = Path(tempfile.mkdtemp())
            self.addCleanup(shutil.rmtree, run)
            for relative in ("operator/tracking_debug", "operator/tower_b/tracking_debug"):
                (run / relative).mkdir(parents=True)
                rows = ["pan_rad,tilt_rad", "0.0,0.0",
                        f"{value if 'tower_b' in relative else '0.0'},0.0"]
                (run / relative / "steps.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
            (run / "ground_truth.csv").write_text("sim_time_s,x\n0,1\n", encoding="utf-8")
            runs.append(run)
        traces = score.compare_traces(*runs)
        self.assertEqual(traces["steps"]["differing_rows"], 0)
        self.assertEqual(traces["steps_tower_b"]["differing_rows"], 1)
        self.assertAlmostEqual(traces["steps_tower_b"]["max_abs_difference"], 0.1)
        shutil.rmtree(runs[1] / "operator/tower_b")
        self.assertEqual(score.compare_traces(*runs)["steps_tower_b"], "missing")


class StackedTests(unittest.TestCase):
    """A tower on another tower's static base (tests/data/stacked_tower_layout.yaml)."""

    def stacked(self, lift: float | None = None) -> Path:
        root = dual_root(self, STACKED_LAYOUT)
        if lift is not None:
            path = root / "config/towers.yaml"
            document = yaml.safe_load(path.read_text(encoding="utf-8"))
            document["towers"]["tower_b"]["mount"]["translation_m"] = [0.0, 0.0, lift]
            path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        return root

    def test_the_stacked_base_hangs_from_the_lower_base(self):
        frames = {f.name: f for f in geometry.load_tower_geometry(self.stacked()).frames}
        self.assertEqual(frames["tower_b/tower_base"].parent, "tower_base")
        self.assertEqual(frames["tower_b/tower_base"].translation_m, (0.0, 0.0, 0.7))
        poses = geometry.home_poses(tuple(frames.values()))
        self.assertAlmostEqual(poses["tower_b/sensor_head"][0][2], 0.28 + 0.70 + 0.305 + 0.05)

    def test_the_world_node_takes_the_vehicle_frame_pose_and_a_bracket(self):
        root = self.stacked()
        self.assertEqual(geometry.tower_proto_fields(root)["tower_b"]["translation"], "0 0 0.98")
        text = launch_world(self, root)
        self.assertEqual(text.count("DEF EO_TOWER_BRACKET_TOWER_B Solid"), 1)
        bracket = text[text.index("DEF EO_TOWER_BRACKET_TOWER_B"):]
        bracket = bracket[:bracket.index("physics Physics { density 2700 }") + 1]
        # A Solid with a collision box per bar (post, arm), aluminium density, no joint.
        self.assertIn('name "tower_b bracket"', bracket)
        self.assertEqual(bracket.count("Box { size 0.04 0.04 0.66 }"), 2)
        self.assertEqual(bracket.count("Box { size 0.315 0.04 0.04 }"), 2)
        self.assertLess(bracket.index("children ["), bracket.index("boundingObject Group"))
        self.assertNotIn("Joint", bracket)
        self.assertNotIn("EO_TOWER_BRACKET_TOWER_A", text)
        self.assertNotIn("EO_TOWER_BRACKET", launch_world(self, dual_root(self)))

    def test_the_bracket_stands_behind_the_lower_heads_sweep(self):
        root = self.stacked()
        layout = load_layout(root)
        frames = geometry.load_tower_geometry(root).frames
        post, arm = placement.bracket_parts(layout, layout.towers[1], frames)
        sweep = placement.tower_parts(layout, layout.towers[0], frames)[3]
        self.assertLess(post.x, 0.0)
        self.assertGreater(-post.half_x - post.x, sweep.radius)       # wholly outside the sweep
        self.assertAlmostEqual(post.z_min, 0.26)                       # tower_a's base level
        self.assertAlmostEqual(arm.z_max, 0.96)                        # under tower_b's base
        self.assertGreaterEqual(arm.z_min, sweep.z_max)
        self.assertEqual(placement.bracket_parts(layout, layout.towers[0], frames), [])
        self.assertEqual(placement.placement_problems(root), [])

    def test_a_stack_too_low_for_the_lower_head_is_refused(self):
        problems = placement.placement_problems(self.stacked(0.60))
        self.assertTrue(any("tower_a's tilt assembly and tower_b's base overlap" in p for p in problems), problems)
        self.assertEqual(placement.placement_problems(self.stacked(0.65)), [])

    def test_the_tower_view_keeps_the_lower_base_as_a_mount_frame(self):
        from eo_debug.analysis.truth import FrameTree
        frames = geometry.load_tower_geometry(self.stacked()).frames
        view = FrameTree.from_frames(frames).for_tower("tower_b/")
        self.assertEqual(view.frames["tower_base"]["parent"], "mount:tower_base")
        self.assertEqual(view.frames["mount:tower_base"]["parent"], "vehicle")
        self.assertNotIn("pan", [n for n in view.frames if n.startswith("mount:")])
        z, current = 0.0, "sensor_head"
        while current != "vehicle":
            z += view.frames[current]["translation_m"][2]
            current = view.frames[current]["parent"]
        self.assertAlmostEqual(z, 0.28 + 0.70 + 0.305 + 0.05)
        self.assertTrue(np.allclose(view.head_in_vehicle(np.zeros(1), np.zeros(1))[0], np.eye(3)))


class RidingTests(unittest.TestCase):
    """A tower on another tower's sensor head (tests/data/riding_tower_layout.yaml)."""

    def riding(self, translation: list[float] | None = None) -> Path:
        root = dual_root(self, RIDING_LAYOUT)
        if translation is not None:
            path = root / "config/towers.yaml"
            document = yaml.safe_load(path.read_text(encoding="utf-8"))
            document["towers"]["tower_b"]["mount"]["translation_m"] = translation
            path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        return root

    def test_the_riding_base_hangs_from_the_lower_sensor_head(self):
        frames = {f.name: f for f in geometry.load_tower_geometry(self.riding()).frames}
        self.assertEqual(frames["tower_b/tower_base"].parent, "sensor_head")
        self.assertEqual(frames["tower_b/tower_base"].translation_m, (-0.1, 0.0, 0.1))
        poses = geometry.home_poses(tuple(frames.values()))
        # Home: on top of tower_a's head, right over its tilt axis.
        self.assertAlmostEqual(poses["tower_b/tower_base"][0][0], 0.0)
        self.assertAlmostEqual(poses["tower_b/tower_base"][0][2], 0.28 + 0.305 + 0.05 + 0.1)

    def test_the_world_nests_the_riding_tower_in_the_lower_head(self):
        root = self.riding()
        self.assertEqual(geometry.tower_proto_fields(root)["tower_b"]["translation"], "-0.1 0 0.1")
        text = launch_world(self, root)
        first = text.index("DEF EO_SENSOR_TOWER EoSensorTower")
        slot = text.index("headSlot [", first)
        rider = text.index("DEF EO_SENSOR_TOWER_TOWER_B EoSensorTower", slot)
        spacer = text.index("DEF EO_TOWER_SPACER_TOWER_B Solid", rider)
        body = text[spacer:text.index("physics Physics { density 2700 }", spacer)]
        self.assertIn('name "tower_b spacer"', body)
        self.assertEqual(body.count("Pose { translation -0.06 0 0.065 rotation 0 0 1 0 children [ "), 2)
        self.assertIn("boundingObject Group", body)
        start, end = geometry._world_towers(text, Path("w.wbt"))["tower_a"]
        self.assertTrue(start < slot < rider < spacer < end)
        self.assertEqual(text.count("EoSensorTower {"), 2)
        self.assertNotIn("EO_TOWER_BRACKET", text)

    def test_the_example_clears_its_parent_and_a_low_mount_is_refused(self):
        self.assertEqual(placement.placement_problems(self.riding()), [])
        problems = placement.placement_problems(self.riding([-0.1, 0.0, 0.08]))
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("tower 'tower_b' riding 'tower_a''s sensor head can hit it: tower_b's base and "
                      "tower_a's pan body", problems[0])

    def test_the_riding_spacer_fills_the_gap_under_the_base(self):
        root = self.riding()
        layout = load_layout(root)
        frames = geometry.load_tower_geometry(root).frames
        centre, size = placement.spacer_box(layout, layout.towers[1], frames)
        self.assertEqual(tuple(round(v, 9) for v in centre), (-0.06, 0.0, 0.065))
        self.assertEqual(tuple(round(v, 9) for v in size), (0.04, 0.04, 0.03))
        self.assertIsNone(placement.spacer_box(layout, layout.towers[0], frames))

    def test_other_towers_see_the_riders_whole_reach(self):
        root = self.riding()
        layout = load_layout(root)
        frames = geometry.load_tower_geometry(root).frames
        envelope = placement.riding_envelope(layout, layout.towers[1], frames)
        lower = placement.tower_parts(layout, layout.towers[0], frames)[3]
        self.assertGreater(envelope.radius, lower.radius)
        self.assertGreater(envelope.z_max, lower.z_max + 0.4)       # the rider stands on the head

    def test_lower_plus_theta_and_upper_minus_theta_keep_the_upper_head_still(self):
        from eo_debug.analysis.truth import FrameTree
        frames = geometry.load_tower_geometry(self.riding()).frames
        view = FrameTree.from_frames(frames).for_tower("tower_b/")
        self.assertEqual(sorted(view.mount_joints), ["mount:pan", "mount:tilt"])
        theta = np.radians([0.0, 20.0, -75.0])
        zero = np.zeros(3)
        still = view.head_in_vehicle(-theta, zero, {"mount:pan": theta, "mount:tilt": zero})
        self.assertTrue(np.allclose(still, np.eye(3)))
        carried = view.head_in_vehicle(zero, zero, {"mount:pan": theta, "mount:tilt": zero})
        self.assertFalse(np.allclose(carried[1], np.eye(3)))
        with self.assertRaisesRegex(ValueError, "their angles are needed"):
            view.head_in_vehicle(zero, zero)


class HowToTests(unittest.TestCase):
    def test_the_how_to_shows_the_tested_dual_layout(self):
        text = (ROOT / "docs/how-to/use-two-towers.md").read_text(encoding="utf-8")
        blocks = [yaml.safe_load(block) for block in re.findall(r"```yaml\n(.*?)```", text, re.S)]
        for layout in (DUAL_LAYOUT, STACKED_LAYOUT, RIDING_LAYOUT):
            with self.subTest(layout=layout.name):
                self.assertIn(yaml.safe_load(layout.read_text(encoding="utf-8")), blocks)


if __name__ == "__main__":
    unittest.main()
