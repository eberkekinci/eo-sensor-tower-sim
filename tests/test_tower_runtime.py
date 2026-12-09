"""Per-tower runtime: device slices, carried cameras, ports and off-tower refusals."""
from __future__ import annotations

import importlib
import math
import shutil
import sys
import tempfile
import types
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root  # noqa: E402
set_project_root(ROOT)

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.config_loader import ConfigError, load_acquisition_config  # noqa: E402
from eo_acquisition.diagnostics import DiagnosticLog  # noqa: E402
from eo_acquisition.producers import build_native_producers  # noqa: E402
from eo_acquisition.samples import PanTiltState, Provenance, SampleMeta  # noqa: E402
from eo_gimbal_control.commands import FovCommand, RejectReason, resolve_fov  # noqa: E402
from eo_gimbal_control.config import load_control_config  # noqa: E402
from eo_network.config import load_network_config, port_table  # noqa: E402
from eo_network.protocol import load_command_protocol  # noqa: E402
from eo_operator.config import load_operator_config  # noqa: E402
from eo_operator.protocol import OperatorRequest  # noqa: E402
from eo_runtime.controllers.tower_runtime import TowerRuntime  # noqa: E402
from eo_tracking.config import load_tracking_config  # noqa: E402
from eo_tracking.measurement import TrackingMeasurement  # noqa: E402

NODE_TYPES = ("CAMERA", "INERTIAL_UNIT", "GYRO", "ACCELEROMETER", "DISTANCE_SENSOR",
              "POSITION_SENSOR", "ROTATIONAL_MOTOR")
NODE = types.SimpleNamespace(**{name: index for index, name in enumerate(NODE_TYPES)})
NODE_OF = {"Camera": NODE.CAMERA, "InertialUnit": NODE.INERTIAL_UNIT, "Gyro": NODE.GYRO,
           "Accelerometer": NODE.ACCELEROMETER, "DistanceSensor": NODE.DISTANCE_SENSOR,
           "PositionSensor": NODE.POSITION_SENSOR, "RotationalMotor": NODE.ROTATIONAL_MOTOR}


def discovery_module():
    """eo_acquisition.discovery imported against a stub Webots `controller` module."""
    stub = types.ModuleType("controller")
    stub.Node, stub.Robot = NODE, object
    with patch.dict(sys.modules, {"controller": stub}):
        sys.modules.pop("eo_acquisition.discovery", None)
        return importlib.import_module("eo_acquisition.discovery")


class FakeDevice:
    def __init__(self, name: str, node_type: str) -> None:
        self.name, self.node_type, self.period, self.fov = name, NODE_OF[node_type], 0, 1.0
        self.velocity = None

    def getName(self): return self.name
    def getNodeType(self): return self.node_type
    def enable(self, period): self.period = period
    def getSamplingPeriod(self): return self.period
    def getWidth(self): return 640
    def getHeight(self): return 512
    def getMinFov(self): return 0.01
    def getMaxFov(self): return 3.0
    def getFov(self): return self.fov
    def setFov(self, value): self.fov = value
    def setPosition(self, value): pass
    def setVelocity(self, value): self.velocity = value


class FakeRobot:
    """A Robot holding the given frozen device entries."""

    def __init__(self, entries) -> None:
        self.devices = [FakeDevice(entry.name, entry.node_type) for entry in entries]

    def getNumberOfDevices(self): return len(self.devices)
    def getDeviceByIndex(self, index): return self.devices[index]

    def getDevice(self, name):
        return next((device for device in self.devices if device.name == name), None)


def layout_root(test: unittest.TestCase, cameras: list[str]) -> Path:
    """A disposable copy of config/ whose one tower carries `cameras`."""
    directory = Path(tempfile.mkdtemp())
    test.addCleanup(shutil.rmtree, directory)
    shutil.copytree(ROOT / "config", directory / "config")
    path = directory / "config/towers.yaml"
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    document["towers"]["tower_a"]["cameras"] = cameras
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return directory


class DeviceTableTests(unittest.TestCase):
    def test_the_default_tower_and_vehicle_make_the_frozen_table(self):
        self.assertEqual(dt.devices_for(dt.CAMERA_NAMES), dt.DEVICES)
        self.assertEqual([entry.name for entry in dt.VEHICLE_DEVICES], list(dt.VEHICLE_IMU_COMPONENTS))
        tower = dt.tower_devices(dt.CAMERA_NAMES)
        self.assertEqual(set(tower) | set(dt.VEHICLE_DEVICES), set(dt.DEVICES))

    def test_a_tower_lists_only_its_cameras(self):
        self.assertEqual([entry.name for entry in dt.tower_devices(("cam3",))], [
            "cam3", *dt.PAYLOAD_IMU_COMPONENTS, dt.LRF_NAME, dt.PAN_POSITION_SENSOR,
            dt.TILT_POSITION_SENSOR, dt.PAN_MOTOR, dt.TILT_MOTOR])
        self.assertEqual([entry.name for entry in dt.tower_devices(("cam1", "cam2"))][:2], ["cam1", "cam2"])

    def test_a_prefixed_tower_prefixes_every_device_name(self):
        names = [entry.name for entry in dt.tower_devices(("cam1",), "tower_b/")]
        self.assertTrue(all(name.startswith("tower_b/") for name in names))
        self.assertIn("tower_b/pan_motor", names)


class CarriedCameraTests(unittest.TestCase):
    def test_acquisition_and_network_carry_only_the_towers_cameras(self):
        for cameras, expected in ((["cam3"], ["cam3"]), (["cam2", "cam1"], ["cam1", "cam2"])):
            with self.subTest(cameras=cameras):
                root = layout_root(self, cameras)
                acquisition = load_acquisition_config(root)
                self.assertEqual(list(acquisition.cameras), expected)
                self.assertEqual([c.camera_id for c in acquisition.cameras.values()],
                                 [int(name[-1]) for name in expected])
                network = load_network_config(root, acquisition.cameras)
                self.assertEqual(list(network.video), expected)
                self.assertEqual(network.video[expected[0]].camera_id, int(expected[0][-1]))
                (ports,) = port_table(network, (0,), 5800).values()
                self.assertEqual(ports.telemetry["gimbal_state"].port, 5714)
                self.assertEqual(network.video[expected[-1]].endpoint.port,
                                 {"cam1": 5600, "cam2": 5602, "cam3": 5604}[expected[-1]])

    def test_the_default_layout_still_carries_all_three(self):
        self.assertEqual(list(load_acquisition_config(ROOT).cameras), list(dt.CAMERA_NAMES))

    def test_a_catalog_name_must_match_its_id(self):
        root = layout_root(self, ["cam1"])
        path = root / "config/sensors.yaml"
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
        document["cameras"]["wide"] = document["cameras"].pop("cam1")
        path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
        with self.assertRaisesRegex(ConfigError, "cameras.wide must be named 'cam1'"):
            load_acquisition_config(root)


class DiscoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.discovery = discovery_module()

    def test_tower_and_vehicle_slices(self):
        acquisition = load_acquisition_config(layout_root(self, ["cam3"]))
        entries = dt.tower_devices(acquisition.cameras)
        robot = FakeRobot(entries + dt.VEHICLE_DEVICES)
        log = DiagnosticLog("test", echo=False)
        tower = self.discovery.discover_devices(robot, acquisition, log, entries=entries)
        vehicle = self.discovery.discover_devices(robot, acquisition, log, entries=dt.VEHICLE_DEVICES)
        self.assertEqual(set(tower.devices), {entry.name for entry in entries})
        self.assertEqual(set(vehicle.devices), set(dt.VEHICLE_IMU_COMPONENTS))
        self.assertEqual([p.stream for p in build_native_producers(tower, acquisition, log).producers],
                         ["cam3", dt.STREAM_PAYLOAD_IMU, dt.STREAM_LRF, dt.STREAM_PAN_TILT])
        self.assertEqual([p.stream for p in build_native_producers(vehicle, acquisition, log).producers],
                         [dt.STREAM_VEHICLE_IMU])
        with self.assertRaisesRegex(self.discovery.DeviceError, "not a camera on this tower"):
            tower.camera("cam1")

    def test_a_carried_camera_missing_from_the_world_is_refused(self):
        acquisition = load_acquisition_config(layout_root(self, ["cam1", "cam3"]))
        robot = FakeRobot(dt.tower_devices(("cam3",)) + dt.VEHICLE_DEVICES)
        with self.assertRaisesRegex(self.discovery.DeviceError, "'cam1'.*found 0"):
            self.discovery.discover_devices(robot, acquisition, DiagnosticLog("test", echo=False),
                                            entries=dt.tower_devices(acquisition.cameras))

    def test_prefixed_devices_are_registered_under_their_frozen_names(self):
        acquisition = load_acquisition_config(ROOT)
        entries = dt.tower_devices(acquisition.cameras, "tower_b/")
        registry = self.discovery.discover_devices(
            FakeRobot(entries), acquisition, DiagnosticLog("test", echo=False),
            entries=entries, prefix="tower_b/")
        self.assertEqual(registry.get(dt.PAN_MOTOR).name, "tower_b/pan_motor")


class Registry:
    """A discovered tower slice: fake devices by frozen name."""

    def __init__(self, acquisition) -> None:
        self.devices = {entry.name: FakeDevice(entry.name, entry.node_type)
                        for entry in dt.tower_devices(acquisition.cameras)}
        for name, camera in acquisition.cameras.items():
            self.devices[name].fov = camera.initial_fov_rad

    def get(self, name): return self.devices[name]
    def camera(self, name): return self.devices[name]


class Backend:
    def open_datagram_receiver(self, host, port, timeout_ms):
        return types.SimpleNamespace(host=host, port=port)


class TowerRuntimeTests(unittest.TestCase):
    def runtime(self, cameras):
        root = layout_root(self, cameras)
        acquisition = load_acquisition_config(root)
        control = load_control_config(root, acquisition)
        network = load_network_config(root, acquisition.cameras)
        log = DiagnosticLog("test", echo=False)
        ports = replace(port_table(network, (0,), 5800)[0], operator_port=0)  # ephemeral OP1 socket
        spec = types.SimpleNamespace(name="tower_a", device_prefix="")
        runtime = TowerRuntime(
            spec=spec, acquisition=acquisition, control=control, registry=Registry(acquisition),
            ports=ports, network=network, backend=Backend(), diagnostics=log,
            operator_config=load_operator_config(ROOT), operator_codec=None,
            tracking_config=load_tracking_config(ROOT), measurement_codec="eom2",
            command_protocol=load_command_protocol("eot1"), step_s=0.008)
        self.addCleanup(runtime.operator_source.close)
        outputs = types.SimpleNamespace(
            fov=types.SimpleNamespace(snapshot=runtime.initial_fov_rad, set=lambda *a: None),
            video_senders={}, telemetry_senders={})
        pipeline = types.SimpleNamespace(queue_stats=dict, worker_stats=dict)
        runtime.attach(outputs=outputs, pipeline=pipeline, stats_interval_s=1.0, status_identity={})
        return runtime

    def step(self, runtime, now=0.008):
        meta = SampleMeta(dt.STREAM_PAN_TILT, 1, now, Provenance.NATIVE)
        batch = []
        runtime.step(now, 0, {dt.STREAM_PAN_TILT: PanTiltState(meta, 0.0, 0.0)}, batch)
        return batch

    def test_a_one_camera_tower_reports_nan_for_the_absent_fov_slots(self):
        runtime = self.runtime(["cam3"])
        self.assertEqual(runtime.cameras, ((3, "cam3"),))
        (stream, report), = self.step(runtime)
        self.assertEqual(stream, "gimbal_state")
        self.assertTrue(math.isnan(report.active_fov_cam1_rad))
        self.assertTrue(math.isnan(report.active_fov_cam2_rad))
        status = runtime._operator_status(0.008, (0.0, 0.0))
        self.assertEqual(list(status["actual_fov_deg"]), ["3"])

    def test_nan_fov_slots_cross_the_wire(self):
        from eo_network.protocols.eot1 import Eot1TelemetryProtocol
        from eo_network.rtp_clock import RtpClock
        from eo_network.senders import GimbalStateSender
        runtime = self.runtime(["cam3"])
        (_stream, report), = self.step(runtime)
        sent = []
        sender = types.SimpleNamespace(send=lambda payload: sent.append(payload) or len(payload),
                                       close=lambda: None)
        GimbalStateSender(sender, RtpClock(90000, 0), runtime.diagnostics).consume(report)
        values = Eot1TelemetryProtocol().decode(sent[0], "gimbal_state").values
        self.assertTrue(math.isnan(values.active_fov_cam1_rad))
        self.assertTrue(math.isnan(values.active_fov_cam2_rad))

    def test_a_two_camera_tower_reports_both_wide_cameras(self):
        runtime = self.runtime(["cam1", "cam2"])
        (_stream, report), = self.step(runtime)
        cameras = runtime.acquisition.cameras
        self.assertEqual(report.active_fov_cam1_rad, cameras["cam1"].initial_fov_rad)
        self.assertEqual(report.active_fov_cam2_rad, cameras["cam2"].initial_fov_rad)
        self.assertEqual(list(runtime._operator_status(0.008, (0.0, 0.0))["actual_fov_deg"]), ["1", "2"])

    def test_off_tower_cameras_are_refused_and_counted(self):
        runtime = self.runtime(["cam3"])
        self.step(runtime)
        rejected = resolve_fov(FovCommand(0.0, 1, 1, math.radians(70)), runtime.acquisition.cameras)
        self.assertEqual(rejected.reason, RejectReason.UNKNOWN_CAMERA)
        self.assertIn("not on this tower", rejected.detail)
        operator = runtime.operator
        before = operator.stats["rejected"]
        operator.step(0.016, (0.0, 0.0), [], [FovCommand(0.016, 1, 1, math.radians(70))])
        self.assertEqual(operator.stats["rejected"], before + 1)
        measurement = TrackingMeasurement(1, 1, round(0.016e9), 1, math.radians(70), True, False, False,
                                          5., -3., 0., 0., 0.016)
        operator.step(0.024, (0.0, 0.0), [], [measurement])
        self.assertEqual(operator.stats["rejected"], before + 2)
        self.assertIn("camera_id 1 is not on this tower", operator.message)
        operator.step(0.032, (0.0, 0.0), [OperatorRequest(1, "ZOOM", ("1", "1"))], [])
        self.assertEqual(operator.stats["rejected"], before + 3)
        self.assertIn("camera 1 is not on this tower", operator.message)

    def test_shutdown_zeroes_the_towers_motors(self):
        runtime = self.runtime(["cam1"])
        runtime.stop_motion()
        self.assertEqual(runtime.registry.get(dt.PAN_MOTOR).velocity, 0.0)
        self.assertEqual(runtime.registry.get(dt.TILT_MOTOR).velocity, 0.0)


if __name__ == "__main__":
    unittest.main()
