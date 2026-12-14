"""The default layout reproduces the single tower recorded before the layout refactor.

See tests/tower_layout_golden.py for what is recorded and how to regenerate it.
The goldens were recorded on Linux (glibc), where the comparison is exact. Other
platforms' maths libraries may round in the last bit, so there floats agree
within FLOAT_TOLERANCE, raw encoded bytes ("hex") are not compared, and their
decoded values are compared instead.
"""
import copy
import json
import math
import struct
import sys
import unittest
import zlib

from camera_fixtures import fix_camera
from tower_layout_golden import GOLDEN, ROOT, scripted_scenario, snapshot

from eo_network import protocol as proto
from eo_network import wire
from eo_network.protocols import eot1
from eo_runtime import geometry

EXACT = sys.platform.startswith("linux")
FLOAT_TOLERANCE = (1e-12, 1e-9)   # (absolute, relative)

#: Approved renames since the golden was recorded (owner, 2026-12-07). Applied to
#: every string and key of the recorded golden; the frame-tree version and the
#: geometry datagrams, which encode names, are then recomputed from the renamed
#: recorded frames with the project's own encoders. Nothing else may differ.
RENAMES = {"cam1_rgb": "cam1", "cam2_mono": "cam2", "cam3_mono": "cam3"}


#: Approved (owner, 2026-12-08): the device table's configuration pointers follow
#: the payload IMU, LRF, position sensors and motors into the tower type.
DEVICE_CONFIG_MOVES = {
    ("imus.payload_imu", "config/sensors.yaml"): ("tower_types.<type>.sensors.payload_imu", "config/towers.yaml"),
    ("lrf.lrf_range", "config/sensors.yaml"): ("tower_types.<type>.sensors.lrf_range", "config/towers.yaml"),
    ("position_sensors.pan_position_sensor", "config/sensors.yaml"):
        ("tower_types.<type>.sensors.pan_position_sensor", "config/towers.yaml"),
    ("position_sensors.tilt_position_sensor", "config/sensors.yaml"):
        ("tower_types.<type>.sensors.tilt_position_sensor", "config/towers.yaml"),
    ("gimbal.motors.pan_motor", "config/gimbal.yaml"): ("tower_types.<type>.motors.pan_motor", "config/towers.yaml"),
    ("gimbal.motors.tilt_motor", "config/gimbal.yaml"): ("tower_types.<type>.motors.tilt_motor", "config/towers.yaml"),
}


#: Approved (owner, 2026-12-08, session 03): the tower PROTO became a template with named
#: towers, so the vehicle IMU moved to its own EoVehicleImu node (mount now in the
#: vehicle frame) and the launcher also writes these fields. Every value equals the
#: EoSensorTower default that ran before (tests/test_sensor_geometry.py checks the
#: defaults against configuration), so the simulated tower is unchanged.
ADDED_TOWER_FIELDS = {
    "cam1Present": "TRUE", "cam1Name": '"cam1"', "cam1DefaultFovRad": "1.2217304763960306",
    "cam1MinFovRad": "0.8726646259971648", "cam1MaxFovRad": "1.5707963267948966",
    "cam2Present": "TRUE", "cam2Name": '"cam2"', "cam2DefaultFovRad": "0.6981317007977318",
    "cam2MinFovRad": "0.4363323129985824", "cam2MaxFovRad": "0.9599310885968813",
    "cam3Present": "TRUE", "cam3Name": '"cam3"', "cam3DefaultFovRad": "0.13962634015954636",
    "cam3MinFovRad": "0.08726646259971647", "cam3MaxFovRad": "0.17453292519943295",
    "towerBaseSize": "0.25 0.2 0.04", "mastSize": "0.05 0.05 0.28",
    "panBodySize": "0.14 0.14 0.05", "panBodyMassKg": "1.5",
    "panBodyInertiaMatrix": "[ 0.008 0.008 0.01, 0.0 0.0 0.0 ]",
    "tiltBodySize": "0.1 0.1 0.08", "sensorHeadSize": "0.16 0.12 0.1", "tiltAssemblyMassKg": "2.0",
    "tiltAssemblyInertiaMatrix": "[ 0.01 0.015 0.018, 0.0 0.0 0.0 ]",
    "panJointDampingNms": "0.5", "tiltJointDampingNms": "0.5",
    "panMotorMaxTorqueNm": "20.0", "panMotorMaxVelocityRadS": "2.0944",
    "tiltMotorMaxTorqueNm": "20.0", "tiltMotorMaxVelocityRadS": "1.5708",
    "devicePrefix": '""',
}
#: Approved (owner, 2026-12-08, session 04): the network configuration gains the port
#: offset between tower port blocks. Block 0 keeps every recorded port.
ADDED_NETWORK_FIELDS = {"port_block_step": 1000}
#: Approved (owner, 2026-12-14, fix session 12): EOT1 version 2. Every datagram's
#: header carries version 2, and gimbal state gains camera 3's active FOV after
#: camera 2's (payload offset 72). Camera 3 zooms through presets 6/8/10 deg from
#: its recorded 8 deg. The recorded datagrams are re-framed with only those changes;
#: the scripted scenario is compared with camera 3 fixed again, as recorded (its
#: zoom steps are tests/test_camera_layouts.py's).
EOT1_VERSION = 2
GIMBAL_CAM3_OFFSET = 72
CAMERA3_ZOOM = {"fov_commandable": True,
                "fov_presets_rad": [math.radians(6.0), math.radians(8.0), math.radians(10.0)]}
MOVED_TO_VEHICLE_IMU = {"vehicleImuMountTranslation": "translation", "vehicleImuMountRotation": "rotation"}


def _vec(text):
    return tuple(float(value) for value in text.split())


def templated_tower(want):
    """The recorded tower sections in the templated-PROTO form, value for value."""
    old = want["tower_proto_fields"]
    base = (_vec(old["translation"]), geometry.quaternion_from_axis_angle(
        _vec(old["rotation"])[:3], _vec(old["rotation"])[3]))
    axis = _vec(old["vehicleImuMountRotation"])
    imu = geometry.compose(base, (_vec(old["vehicleImuMountTranslation"]),
                                  geometry.quaternion_from_axis_angle(axis[:3], axis[3])))
    vehicle_imu = {"translation": geometry._sfvec(imu[0]), "rotation": geometry._rotation(imu[1])}
    tower = {name: value for name, value in old.items() if name not in MOVED_TO_VEHICLE_IMU}
    tower.update(ADDED_TOWER_FIELDS)
    order = {name: index for index, name in enumerate(geometry.MANAGED_PROTO_FIELDS)}
    names = sorted(tower, key=lambda name: order.get(name, len(order)))
    want["tower_proto_fields"] = {"towers": {"tower_a": dict(sorted(tower.items()))},
                                  "vehicle_imu": dict(sorted(vehicle_imu.items()))}
    want["managed_proto_fields"] = {"EoSensorTower": names, "EoVehicleImu": ["translation", "rotation"]}
    old_managed = set(old)
    for world, lines in want["launch_worlds"].items():
        own = [line for line in lines if line.split()[0] not in old_managed]
        want["launch_worlds"][world] = {
            "tower_a": [f"{name} {tower[name]}" for name in names] + ['towerName "tower_a"'] + own,
            "EoVehicleImu": [f"{name} {value}" for name, value in vehicle_imu.items()],
        }


def as_version_2(datagram_hex, insert_at=None, insert=b""):
    """A recorded version-1 datagram re-framed as version 2, with `insert` placed at
    payload offset `insert_at`, its length and CRC32 recomputed."""
    datagram = bytearray.fromhex(datagram_hex)
    header, payload = datagram[:wire.HEADER_BYTES], datagram[wire.HEADER_BYTES:]
    if insert_at is not None:
        payload[insert_at:insert_at] = insert
    header[4] = EOT1_VERSION
    struct.pack_into("!H", header, 6, len(payload))
    struct.pack_into("!I", header, 28, 0)
    framed = header + payload
    struct.pack_into("!I", framed, 28, zlib.crc32(bytes(framed)) & 0xFFFF_FFFF)
    return framed.hex()


def eot1_version_2(want):
    for profile in want["acquisition"].values():
        if isinstance(profile, dict):
            profile["cameras"]["cam3"].update(CAMERA3_ZOOM)
    cam3_fov = want["acquisition"]["baseline_25fps"]["cameras"]["cam3"]["initial_fov_rad"]
    for key, entry in want["telemetry"].items():
        if key == "gimbal_state:gimbal_state":
            entry["hex"] = as_version_2(entry["hex"], GIMBAL_CAM3_OFFSET, struct.pack("!d", cam3_fov))
            entry["decoded"]["values"]["active_fov_cam3_rad"] = cam3_fov
        else:
            entry["hex"] = as_version_2(entry["hex"])


def fixed_camera3_scenario():
    """The scripted scenario on the shipped configuration with camera 3 fixed again."""
    from eo_acquisition.config_loader import build_config, load_documents
    sensors, gimbal, simulation = load_documents(ROOT)
    return json.loads(json.dumps(scripted_scenario(
        build_config(fix_camera(copy.deepcopy(sensors)), gimbal, simulation)), allow_nan=False))


def renamed(value):
    if isinstance(value, str):
        for old, new in RENAMES.items():
            value = value.replace(old, new)
        return value
    if isinstance(value, dict):
        return {renamed(key): renamed(item) for key, item in value.items()}
    if isinstance(value, list):
        return [renamed(item) for item in value]
    return value


def _frames(plain_frames):
    return tuple(proto.GeometryFrameValues(
        name=f["name"], parent=f["parent"], translation_m=tuple(f["translation_m"]),
        rotation_xyzw=tuple(f["rotation_xyzw"]),
        joint_axis=None if f["joint_axis"] is None else tuple(f["joint_axis"]))
        for f in plain_frames)


def expected(recorded):
    """The recorded golden, after the approved renames."""
    want = renamed(recorded)
    templated_tower(want)
    want["network"].update(ADDED_NETWORK_FIELDS)
    for device in want["device_table"]["devices"]:
        moved = DEVICE_CONFIG_MOVES.get((device["config_path"], device["config_file"]))
        if moved:
            device["config_path"], device["config_file"] = moved
    frames = _frames(want["geometry"]["frames"])
    version = geometry.geometry_version(frames)
    payload = wire.encode_sensor_geometry(version, frames)
    want["geometry"]["version"] = version
    want["geometry"]["payload"] = {"hex": payload.hex(),
                                   "decoded": json.loads(json.dumps(wire.decode_sensor_geometry(payload)))}
    key = "sensor_geometry:sensor_geometry"
    record = proto.TelemetryRecord(proto.KIND_SENSOR_GEOMETRY, "sensor_geometry", 1, 0, 0,
                                   proto.SensorGeometryValues(version, frames))
    protocol = eot1.Eot1TelemetryProtocol()
    (datagram,) = protocol.encode(record)
    from tower_layout_golden import plain
    want["telemetry"][key] = {"hex": datagram.payload.hex(),
                              "decoded": json.loads(json.dumps(plain(
                                  protocol.decode(datagram.payload, "sensor_geometry"))))}
    eot1_version_2(want)
    return want


def mismatches(got, want, path=""):
    """Paths where got and want differ (beyond FLOAT_TOLERANCE off Linux)."""
    if not EXACT and type(got) is float and type(want) in (float, int):
        absolute, relative = FLOAT_TOLERANCE
        if not math.isclose(got, want, rel_tol=relative, abs_tol=absolute):
            yield path
    elif isinstance(got, dict) and isinstance(want, dict):
        for key in sorted(got.keys() | want.keys()):
            if not EXACT and key == "hex":
                continue
            if key not in got or key not in want:
                yield f"{path}.{key}"
            else:
                yield from mismatches(got[key], want[key], f"{path}.{key}")
    elif isinstance(got, list) and isinstance(want, list):
        if len(got) != len(want):
            yield f"{path}[len {len(got)} != {len(want)}]"
        else:
            for index, (a, b) in enumerate(zip(got, want)):
                yield from mismatches(a, b, f"{path}[{index}]")
    elif type(got) is not type(want) or got != want:
        yield path


class TowerLayoutGoldenTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.recorded = json.loads(GOLDEN.read_text(encoding="utf-8"))
        cls.want = expected(cls.recorded)
        cls.got = json.loads(json.dumps(snapshot(), allow_nan=False))
        cls.shipped_scenario = cls.got["scripted_scenario"]
        cls.got["scripted_scenario"] = fixed_camera3_scenario()

    def test_sections_present(self):
        self.assertEqual(sorted(self.got), sorted(self.want))

    def test_the_shipped_scenario_also_zooms_camera_3(self):
        cam3 = [entry["command"]["fov_rad"] for entry in self.shipped_scenario
                if entry.get("command", {}).get("camera_id") == 3]
        self.assertEqual([round(math.degrees(fov), 9) for fov in cam3], [6, 8, 10, 6, 8, 10])

    def test_each_section_matches(self):
        for section in sorted(self.want):
            with self.subTest(section=section):
                diff = list(mismatches(self.got.get(section), self.want[section], section))
                self.assertEqual(diff[:20], [], f"{len(diff)} differences in {section}")


if __name__ == "__main__":
    unittest.main()
