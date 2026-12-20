"""Configured tower geometry: source of truth, world injection, wire format and codec seam."""
from __future__ import annotations

import math
import re
import shutil
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_acquisition.config_loader import load_acquisition_config
from eo_acquisition.diagnostics import DiagnosticLog
from eo_network import protocol as proto, wire
from eo_network.config import NetworkConfigError, load_network_config
from eo_network.protocols.eot1 import Eot1TelemetryProtocol
from eo_network.protocols.example_compact import CompactTelemetryProtocol
from eo_network.protocols.example_timestamped import LrfPacket, TimestampedLrfProtocol, encode_lrf
from eo_network.rtp_clock import RtpClock
from eo_network.senders import SensorGeometrySample, SensorGeometrySender
from eo_runtime import geometry as geo

# docs/reference/frames-and-units.md, frame by frame.
DOCUMENTED = {
    "tower_base": ("vehicle", (0, 0, 0.28), None),
    "pan": ("tower_base", (0, 0, 0.305), (0, 0, 1)),
    "tilt": ("pan", (0, 0, 0.05), (0, 1, 0)),
    "sensor_head": ("tilt", (0.10, 0, 0), None),
    "cam1": ("sensor_head", (0.105, 0, 0.03), None),
    "cam2": ("sensor_head", (0.105, 0.04, 0), None),
    "cam3": ("sensor_head", (0.105, -0.04, 0), None),
    "payload_imu": ("sensor_head", (0, 0, 0.04), None),
    "lrf_range": ("sensor_head", (0.105, 0, -0.03), None),
    "vehicle_imu": ("vehicle", (0, 0, 0.34), None),
}


def config_copy(test: unittest.TestCase) -> Path:
    """A disposable root holding only the two files the geometry is built from."""
    directory = Path(tempfile.mkdtemp())
    test.addCleanup(shutil.rmtree, directory)
    (directory / "config").mkdir()
    for name in ("towers.yaml", "sensors.yaml"):
        shutil.copy(ROOT / "config" / name, directory / "config" / name)
    return directory


def edit_yaml(path: Path, change) -> None:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    change(document)
    path.write_text(yaml.safe_dump(document), encoding="utf-8")


def proto_defaults(proto: str) -> dict[str, tuple[str, str]]:
    """`field name -> (kind, default text)` of a shipped PROTO's interface."""
    text = (ROOT / "protos" / f"{proto}.proto").read_text(encoding="utf-8")
    interface = text[text.index("PROTO"):text.index("\n]")]
    out = {}
    for line in interface.splitlines():
        match = re.match(r"\s*field\s+(\w+)\s+(\w+)\s+(.*)", line.split("#", 1)[0])
        if match:
            kind, name, value = match.groups()
            out[name] = (kind, value.strip())
    return out


class GeometrySourceTests(unittest.TestCase):
    def test_frames_match_the_documented_frame_map(self):
        geometry = geo.load_tower_geometry(ROOT)
        names = [frame.name for frame in geometry.frames]
        self.assertEqual(set(names), set(DOCUMENTED))
        for index, frame in enumerate(geometry.frames):
            parent, translation, axis = DOCUMENTED[frame.name]
            with self.subTest(frame=frame.name):
                self.assertEqual(frame.parent, parent)
                self.assertTrue(all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(frame.translation_m, translation)))
                self.assertEqual(frame.rotation_xyzw, (0.0, 0.0, 0.0, 1.0))
                self.assertEqual(frame.joint_axis, None if axis is None else tuple(map(float, axis)))
                if frame.parent != "vehicle":
                    self.assertIn(frame.parent, names[:index])  # parents precede children

    def test_proto_defaults_equal_the_configuration(self):
        # A world opened directly runs the PROTO defaults; they must be the shipped config.
        for proto, fields, kinds in (
                ("EoSensorTower", geo.tower_proto_fields(ROOT)["tower_a"], geo.TOWER_FIELD_KINDS),
                ("EoVehicleImu", geo.vehicle_imu_proto_fields(ROOT), geo.VEHICLE_IMU_FIELD_KINDS)):
            defaults = proto_defaults(proto)
            for name, value in fields.items():
                with self.subTest(proto=proto, field=name):
                    kind = kinds[name]
                    self.assertEqual(defaults[name][0], kind)
                    self.assertTrue(geo._same(kind, geo._parse(kind, value), geo._parse(kind, defaults[name][1])),
                                    f"{name}: PROTO default {defaults[name][1]} != configured {value}")

    def test_version_changes_with_any_frame_and_mount_edits_reach_the_tree(self):
        root = config_copy(self)
        before = geo.load_tower_geometry(root)
        self.assertEqual(before.version, geo.load_tower_geometry(root).version)  # stable
        edit_yaml(root / "config/towers.yaml",
                  lambda d: d["tower_types"]["standard"]["sensors"]["lrf_range"]["mount"].__setitem__(
                      "translation_m", [0.105, 0.2, -0.03]))
        after = geo.load_tower_geometry(root)
        self.assertNotEqual(before.version, after.version)
        lrf = next(frame for frame in after.frames if frame.name == "lrf_range")
        self.assertEqual(lrf.translation_m, (0.105, 0.2, -0.03))
        self.assertEqual(geo.tower_proto_fields(root)["tower_a"]["lrfMountTranslation"], "0.105 0.2 -0.03")

    def test_vehicle_imu_stays_in_the_vehicle_frame_when_the_tower_turns(self):
        root = config_copy(self)
        edit_yaml(root / "config/towers.yaml", lambda d: d["towers"]["tower_a"]["mount"].__setitem__(
            "rotation_axis_angle", [0, 0, 1, math.pi / 2]))
        self.assertEqual(geo.vehicle_imu_proto_fields(root), {"translation": "0 0 0.34", "rotation": "0 0 1 0"})
        self.assertNotIn("vehicleImuMountTranslation", geo.tower_proto_fields(root)["tower_a"])

    def test_a_tower_with_fewer_cameras(self):
        for cameras in (["cam3"], ["cam1", "cam2"]):
            with self.subTest(cameras=cameras):
                root = config_copy(self)
                edit_yaml(root / "config/towers.yaml",
                          lambda d: d["towers"]["tower_a"].__setitem__("cameras", cameras))
                names = [frame.name for frame in geo.load_tower_geometry(root).frames]
                self.assertEqual(names, ["tower_base", "pan", "tilt", "sensor_head", *cameras,
                                         "payload_imu", "lrf_range", "vehicle_imu"])
                fields = geo.tower_proto_fields(root)["tower_a"]
                for slot in (1, 2, 3):
                    present = f"cam{slot}" in cameras
                    self.assertEqual(fields[f"cam{slot}Present"], "TRUE" if present else "FALSE")
                    self.assertEqual(f"cam{slot}Name" in fields, present)
                if "cam3" in cameras:
                    self.assertEqual(fields["cam3Name"], '"cam3"')
                    self.assertEqual(fields["cam3DefaultFovRad"], repr(math.radians(8)))
                    self.assertEqual(fields["cam3MountTranslation"], "0.105 -0.04 0")

    def test_type_physics_and_overrides_reach_the_proto(self):
        root = config_copy(self)
        edit_yaml(root / "config/towers.yaml", lambda d: d["towers"]["tower_a"].__setitem__(
            "overrides", {"motors": {"pan_motor": {"max_velocity_rad_s": 3.0}},
                          "structure": {"pan_body": {"mass_kg": 1.75}}}))
        fields = geo.tower_proto_fields(root)["tower_a"]
        self.assertEqual(fields["panMotorMaxVelocityRadS"], "3.0")
        self.assertEqual(fields["panBodyMassKg"], "1.75")
        self.assertEqual(fields["tiltMotorMaxVelocityRadS"], "1.5708")
        self.assertEqual(fields["panBodyInertiaMatrix"], "[ 0.008 0.008 0.01, 0.0 0.0 0.0 ]")
        edit_yaml(root / "config/towers.yaml", lambda d: d["towers"]["tower_a"].__setitem__(
            "overrides", {"structure": {"pan_body": {"mass_kg": -1.0}}}))
        with self.assertRaisesRegex(geo.GeometryConfigError, r"tower 'tower_a' \(standard\): structure\.pan_body\.mass_kg"):
            geo.tower_proto_fields(root)

    def test_second_tower_gets_prefixed_frames_and_devices(self):
        from unittest import mock
        from eo_acquisition import layout as lay
        root = config_copy(self)

        def two(d):
            d["towers"]["tower_a"]["cameras"] = ["cam1", "cam2"]
            d["towers"]["tower_b"] = {"type": "standard", "cameras": ["cam3"], "port_block": 1,
                                      "mount": {"parent": "vehicle", "translation_m": [-0.5, 0.0, 0.28],
                                                "rotation_axis_angle": [0, 0, 1, 0.0]}}
        edit_yaml(root / "config/towers.yaml", two)
        with mock.patch.object(lay, "MAX_TOWERS", 2):
            frames = {frame.name: frame for frame in geo.load_tower_geometry(root).frames}
            fields = geo.tower_proto_fields(root)
        self.assertEqual(frames["tower_b/tower_base"].translation_m, (-0.5, 0.0, 0.28))
        self.assertEqual(frames["tower_b/cam3"].parent, "tower_b/sensor_head")
        self.assertNotIn("cam3", frames)
        self.assertEqual(fields["tower_b"]["devicePrefix"], '"tower_b/"')
        self.assertEqual(fields["tower_b"]["translation"], "-0.5 0 0.28")
        self.assertEqual((fields["tower_a"]["cam3Present"], fields["tower_b"]["cam3Present"]), ("FALSE", "TRUE"))

    def test_invalid_structure_is_refused_with_the_key_named(self):
        root = config_copy(self)
        edit_yaml(root / "config/sensors.yaml", lambda d: d["cameras"]["cam2"].__setitem__("frame", "pan"))
        with self.assertRaisesRegex(geo.GeometryConfigError, "cameras.cam2.frame"):
            geo.load_tower_geometry(root)
        root = config_copy(self)
        edit_yaml(root / "config/towers.yaml",
                  lambda d: d["tower_types"]["standard"]["axes"].__setitem__("tilt_axis", [0, 0, 0]))
        with self.assertRaisesRegex(geo.GeometryConfigError,
                                    r"config/towers\.yaml: tower_types\.standard\.axes\.tilt_axis"):
            geo.load_tower_geometry(root)
        root = config_copy(self)
        edit_yaml(root / "config/towers.yaml",
                  lambda d: d["tower_types"]["standard"]["structure"]["anchors"].pop("pan_m"))
        with self.assertRaisesRegex(geo.GeometryConfigError, "tower_types.standard.structure.anchors.pan_m"):
            geo.load_tower_geometry(root)


class WorldTests(unittest.TestCase):
    def world(self, extra: str = "", text: str | None = None) -> Path:
        directory = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, directory)
        path = directory / "w.wbt"
        text = text if text is not None else (ROOT / "worlds/single_drone.wbt").read_text(encoding="utf-8")
        path.write_text(text.replace("EoSensorTower {", "EoSensorTower {" + extra, 1), encoding="utf-8")
        return path

    def test_shipped_worlds_leave_geometry_to_configuration(self):
        for world in sorted((ROOT / "worlds").glob("*.wbt")):
            if not world.name.startswith("."):
                with self.subTest(world=world.name):
                    geo.check_world_geometry(world, ROOT)

    def test_launch_world_receives_every_configured_field(self):
        path = self.world()
        geo.apply_vehicle_layout(path, ROOT)
        text = path.read_text(encoding="utf-8")
        fields = geo.world_tower_fields(text, path)
        self.assertEqual(set(geo.MANAGED_PROTO_FIELDS) & fields, set(geo.MANAGED_PROTO_FIELDS))
        self.assertIn("panMinStopRad", fields)                        # world's own fields kept
        self.assertIn("    lrfMountTranslation 0.105 0 -0.03", text)
        self.assertIn("    panMotorMaxVelocityRadS 2.0944", text)
        self.assertIn('EoVehicleImu {\n    translation 0 0 0.34\n    rotation 0 0 1 0 }', text)

    def test_launch_world_with_one_camera(self):
        root = config_copy(self)
        edit_yaml(root / "config/towers.yaml", lambda d: d["towers"]["tower_a"].__setitem__("cameras", ["cam3"]))
        path = self.world()
        geo.apply_vehicle_layout(path, root)
        text = path.read_text(encoding="utf-8")
        self.assertIn("    cam1Present FALSE\n    cam2Present FALSE\n    cam3Present TRUE", text)
        self.assertNotIn("cam1Name", text)

    def test_world_that_sets_managed_fields_is_refused(self):
        for extra, field in (("\n    lrfMountTranslation 0.105 0.2 -0.03", "lrfMountTranslation"),
                             ("\n    panBodyMassKg 3", "panBodyMassKg"),
                             ("\n    cam2Present FALSE", "cam2Present"),
                             ('\n    devicePrefix "x/"', "devicePrefix")):
            with self.subTest(field=field):
                with self.assertRaisesRegex(geo.GeometryConfigError, f"{field}.*config/towers.yaml"):
                    geo.apply_vehicle_layout(self.world(extra), ROOT)
        text = (ROOT / "worlds/single_drone.wbt").read_text(encoding="utf-8").replace(
            "EoVehicleImu { }", "EoVehicleImu { translation 0 0 1 }")
        with self.assertRaisesRegex(geo.GeometryConfigError, "EoVehicleImu.translation"):
            geo.apply_vehicle_layout(self.world(text=text), ROOT)

    def test_towers_are_matched_by_name(self):
        shipped = (ROOT / "worlds/single_drone.wbt").read_text(encoding="utf-8")
        renamed = shipped.replace('towerName "tower_a"', 'towerName "tower_b"')
        with self.assertRaisesRegex(geo.GeometryConfigError,
                                    r"first tower is 'tower_a' but the world has no.*EoSensorTower \['tower_b'\]"):
            geo.check_world_geometry(self.world(text=renamed), ROOT)
        unnamed = shipped.replace('      towerName "tower_a"\n', "")
        geo.check_world_geometry(self.world(text=unnamed), ROOT)          # omitted: tower_a
        second = shipped.replace("DEF EO_SENSOR_TOWER EoSensorTower {",
                                 'EoSensorTower { towerName "tower_c" }\n    DEF EO_SENSOR_TOWER EoSensorTower {')
        with self.assertRaisesRegex(geo.GeometryConfigError, r"EoSensorTower \['tower_c'\] is not in"):
            geo.check_world_geometry(self.world(text=second), ROOT)
        twice = shipped.replace("DEF EO_SENSOR_TOWER EoSensorTower {", "EoSensorTower { }\n    EoSensorTower {")
        twice = twice.replace('      towerName "tower_a"\n', "")
        with self.assertRaisesRegex(geo.GeometryConfigError, "two EoSensorTower nodes are named 'tower_a'"):
            geo.check_world_geometry(self.world(text=twice), ROOT)
        no_imu = shipped.replace("DEF EO_VEHICLE_IMU EoVehicleImu { }", "")
        with self.assertRaisesRegex(geo.GeometryConfigError, "exactly one EoVehicleImu node, found 0"):
            geo.check_world_geometry(self.world(text=no_imu), ROOT)

    def test_scene_mismatch_is_reported_and_equivalent_rotations_match(self):
        tower = {name: geo._parse(geo.TOWER_FIELD_KINDS[name], text)
                 for name, text in geo.tower_proto_fields(ROOT)["tower_a"].items()}
        imu = {name: geo._parse("SFVec3f", text) for name, text in geo.vehicle_imu_proto_fields(ROOT).items()}

        def mismatches():
            return geo.geometry_mismatches(ROOT, {"tower_a": lambda name, kind: tower[name]},
                                           lambda name, kind: imu[name])

        self.assertEqual(mismatches(), [])
        tower["cam1MountRotation"] = (1.0, 0.0, 0.0, 0.0)             # identity spelled differently
        self.assertEqual(mismatches(), [])
        tower["sensorHeadTranslation"] = (0.2, 0.0, 0.0)
        tower["cam2Present"] = False
        tower["tiltAssemblyInertiaMatrix"] = [(0.01, 0.015, 0.018)]
        imu["translation"] = (0.0, 0.0, 0.06)
        problems = mismatches()
        self.assertEqual(len(problems), 4, problems)
        self.assertIn("tower_a.sensorHeadTranslation is 0.2 0 0 in the world but 0.1 0 0 in configuration",
                      problems[0])
        self.assertIn("tower_a.cam2Present is FALSE in the world but TRUE", problems[1])
        self.assertIn("EoVehicleImu.translation is 0 0 0.06", problems[3])
        missing = geo.geometry_mismatches(ROOT, {"tower_b": lambda name, kind: tower[name]}, None)
        self.assertEqual(missing, ["tower 'tower_a' of config/towers.yaml is not in the scene",
                                   "the scene's tower 'tower_b' is not in config/towers.yaml",
                                   "the scene has no EO_VEHICLE_IMU node"])


class WireAndCodecTests(unittest.TestCase):
    def setUp(self):
        self.geometry = geo.load_tower_geometry(ROOT)
        self.record = proto.TelemetryRecord(proto.KIND_SENSOR_GEOMETRY, "sensor_geometry", 3,
                                            1_008_000_000, 90720, self.geometry)

    def test_layout_round_trips_and_fits_one_datagram(self):
        payload = wire.encode_sensor_geometry(self.geometry.version, self.geometry.frames)
        self.assertLess(wire.HEADER_BYTES + len(payload), 1472)       # one UDP datagram at MTU 1500
        decoded = wire.decode_sensor_geometry(payload)
        self.assertEqual(decoded["version"], self.geometry.version)
        self.assertEqual([proto.GeometryFrameValues(**f) for f in decoded["frames"]], list(self.geometry.frames))

    def test_malformed_layouts_are_refused_by_reason(self):
        payload = wire.encode_sensor_geometry(self.geometry.version, self.geometry.frames)
        cases = {
            "bad_payload_length": [payload[:-1], payload + b"\0"],
            "bad_frame_count": [b"\0\0\0\1\0"],
        }
        flags_at = 5 + 1 + len("tower_base") + 1 + len("vehicle")
        cases["bad_frame_flags"] = [payload[:flags_at] + b"\x80" + payload[flags_at + 1:]]
        name_at = 6
        cases["bad_frame_name"] = [payload[:name_at] + b"\x01" + payload[name_at + 1:]]
        for reason, samples in cases.items():
            for sample in samples:
                with self.subTest(reason=reason):
                    with self.assertRaises(wire.WireError) as caught:
                        wire.decode_sensor_geometry(sample)
                    self.assertEqual(caught.exception.reason, reason)
        bad = replace(self.geometry.frames[0], translation_m=(math.nan, 0.0, 0.0))
        with self.assertRaises(wire.WireError) as caught:
            wire.decode_sensor_geometry(wire.encode_sensor_geometry(1, [bad]))
        self.assertEqual(caught.exception.reason, "non_finite_geometry")
        with self.assertRaises(wire.WireError):
            wire.encode_sensor_geometry(1, [replace(self.geometry.frames[0], name="bad name\n")])

    def test_eot1_decodes_every_telemetry_kind_it_encodes(self):
        protocol = Eot1TelemetryProtocol()
        records = [
            self.record,
            proto.TelemetryRecord(proto.KIND_IMU, "payload_imu", 7, 8_000_000, 720,
                                  proto.ImuValues((0.1, 0.2, 0.3), (1.0, 2.0, 3.0), (0.0, 0.0, 9.81))),
            proto.TelemetryRecord(proto.KIND_ENCODER, "pan_tilt_state", 7, 8_000_000, 720,
                                  proto.EncoderValues(0.5, -0.25)),
            proto.TelemetryRecord(proto.KIND_LRF, "lrf_range", 2, 80_000_000, 7200, proto.LrfValues(152.35, True)),
            proto.TelemetryRecord(proto.KIND_CAMERA_METADATA, "cam2", 4, 40_000_000, 3600,
                                  proto.CameraMetadataValues(2, "cam2", True, 640, 512, 0.7, 0x0E051002, 96)),
            proto.TelemetryRecord(proto.KIND_GIMBAL_STATE, "gimbal_state", 9, 8_000_000, 720,
                                  proto.GimbalStateValues(0.1, 0.2, 0.0, 0.0, None, 0.01, None, 1.2, 0.7, 0.14,
                                                          "ok", "approach_max", "active", None, 3, 1)),
        ]
        for record in records:
            with self.subTest(kind=record.kind):
                (datagram,) = protocol.encode(record)
                self.assertEqual(protocol.decode(datagram.payload, record.stream), record)
        command = wire.encode(wire.MessageType.COMMAND, 1, 0, 0, wire.encode_command(wire.CommandKind.STOP))
        with self.assertRaises(proto.ProtocolError) as caught:
            protocol.decode(command, "lrf_range")
        self.assertEqual(caught.exception.reason, "wrong_message_type")

    def test_custom_codecs_change_both_halves_and_base_delegates(self):
        class Unchanged(proto.TelemetryProtocolBase):
            pass
        (datagram,) = Eot1TelemetryProtocol().encode(self.record)
        self.assertEqual(Unchanged().decode(datagram.payload, "sensor_geometry"), self.record)
        timestamped = TimestampedLrfProtocol()
        lrf = proto.TelemetryRecord(proto.KIND_LRF, "lrf_range", 5, 200_000_000, 0, proto.LrfValues(42.0, True))
        (elrf,) = timestamped.encode(lrf)
        self.assertEqual(elrf.payload, encode_lrf(LrfPacket(5, 200_000_000, 42.0, True)))
        self.assertEqual(timestamped.decode(elrf.payload, "lrf_range"), lrf)
        self.assertEqual(timestamped.decode(datagram.payload, "sensor_geometry"), self.record)  # EOT1 elsewhere
        compact = CompactTelemetryProtocol()
        self.assertEqual(tuple(compact.encode(self.record)), ())                 # no geometry message
        with self.assertRaises(proto.ProtocolError) as caught:
            compact.decode(b"anything", "lrf_range")
        self.assertEqual(caught.exception.reason, "encode_only")

    def test_client_needs_a_protocol_with_decode(self):
        class EncodeOnly:
            def encode(self, record):
                return ()
        with self.assertRaisesRegex(proto.ProtocolLoadError, "has no decode"):
            proto.telemetry_decoder(EncodeOnly(), "mine:EncodeOnly")
        self.assertTrue(callable(proto.telemetry_decoder(Eot1TelemetryProtocol(), "eot1")))


class RecordingDatagramSender:
    def __init__(self):
        self.datagrams = []

    def send(self, data):
        self.datagrams.append(data)

    def close(self):
        pass


class SenderAndConfigTests(unittest.TestCase):
    def test_sender_publishes_the_tree_with_its_own_sequence(self):
        sender = RecordingDatagramSender()
        geometry = geo.load_tower_geometry(ROOT)
        consumer = SensorGeometrySender(sender, RtpClock(90000), DiagnosticLog("test", echo=False))
        consumer.consume(SensorGeometrySample(0.008, geometry))
        consumer.consume(SensorGeometrySample(1.008, geometry))
        records = [Eot1TelemetryProtocol().decode(data, "sensor_geometry") for data in sender.datagrams]
        self.assertEqual([(r.seq, r.sim_time_ns) for r in records], [(1, 8_000_000), (2, 1_008_000_000)])
        self.assertEqual(records[0].values, geometry)
        self.assertEqual(records[1].rtp_timestamp, RtpClock(90000).ticks_for_ns(1_008_000_000))

    def network(self, change):
        directory = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, directory)
        (directory / "config").mkdir()
        shutil.copy(ROOT / "config/network.yaml", directory / "config/network.yaml")
        edit_yaml(directory / "config/network.yaml", change)
        return load_network_config(directory, load_acquisition_config(ROOT).cameras)

    def test_network_config_requires_the_channel_and_a_sane_period(self):
        config = load_network_config(ROOT, load_acquisition_config(ROOT).cameras)
        self.assertEqual((config.telemetry["sensor_geometry"].port, config.sensor_geometry_period_s), (5715, 1.0))
        with self.assertRaisesRegex(NetworkConfigError, "sensor_geometry"):
            self.network(lambda d: d["network"]["outbound"]["telemetry"]["vehicle"].pop("sensor_geometry"))
        for bad in (0.0, 61.0, "1", True):
            with self.subTest(period=bad):
                with self.assertRaisesRegex(NetworkConfigError, "period_s"):
                    self.network(lambda d: d["network"]["outbound"]["telemetry"]["vehicle"]["sensor_geometry"].__setitem__("period_s", bad))


if __name__ == "__main__":
    unittest.main()
