"""The default layout reproduces the single tower recorded before the layout refactor.

See tests/tower_layout_golden.py for what is recorded and how to regenerate it.
The goldens were recorded on Linux (glibc), where the comparison is exact. Other
platforms' maths libraries may round in the last bit, so there floats agree
within FLOAT_TOLERANCE, raw encoded bytes ("hex") are not compared, and their
decoded values are compared instead.
"""
import json
import math
import sys
import unittest

from tower_layout_golden import GOLDEN, snapshot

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

    def test_sections_present(self):
        self.assertEqual(sorted(self.got), sorted(self.want))

    def test_each_section_matches(self):
        for section in sorted(self.want):
            with self.subTest(section=section):
                diff = list(mismatches(self.got.get(section), self.want[section], section))
                self.assertEqual(diff[:20], [], f"{len(diff)} differences in {section}")


if __name__ == "__main__":
    unittest.main()
