'Frozen-name-table-driven Webots device discovery.'

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Final

from controller import Node, Robot

from . import device_table as dt
from .config_loader import AcquisitionConfig
from .diagnostics import EVENT_DEVICE_ENABLED, DiagnosticLog

# Webots node-type-name -> `controller.Node` constant. Resolved here rather than
# in the frozen table so the table itself stays importable outside Webots.
NODE_TYPE_CONSTANTS: Final = {
    "Camera": Node.CAMERA,
    "InertialUnit": Node.INERTIAL_UNIT,
    "Gyro": Node.GYRO,
    "Accelerometer": Node.ACCELEROMETER,
    "DistanceSensor": Node.DISTANCE_SENSOR,
    "RotationalMotor": Node.ROTATIONAL_MOTOR,
    "PositionSensor": Node.POSITION_SENSOR,
}


class DeviceError(RuntimeError):
    """Raised when a frozen device is missing, duplicated, or the wrong type."""


@dataclass(frozen=True)
class DeviceRegistry:
    """Every discovered, type-checked, enabled frozen device, looked up by name."""

    devices: dict[str, Any]
    config: AcquisitionConfig
    #: The tower's device-name prefix ("" in port block 0); `devices` keys omit it.
    prefix: str = ""

    def has(self, name: str) -> bool:
        return name in self.devices

    def get(self, name: str) -> Any:
        entry = dt.entry_for(name)          # raises for a non-frozen name
        try:
            return self.devices[entry.name]
        except KeyError:
            raise DeviceError(f"{name!r} was never discovered on this Robot.") from None

    def camera(self, name: str) -> Any:
        if name not in self.config.cameras:
            raise DeviceError(f"{name!r} is not a camera on this tower; it carries {list(self.config.cameras)}.")
        return self.get(name)


def _resolve_node_type(entry: dt.DeviceEntry) -> int:
    try:
        return NODE_TYPE_CONSTANTS[entry.node_type]
    except KeyError:
        raise DeviceError(
            f"No Webots node-type constant is mapped for {entry.node_type!r} "
            f"(device {entry.name!r}); extend NODE_TYPE_CONSTANTS."
        ) from None


def discover_devices(robot: Robot, config: AcquisitionConfig,
                     diagnostics: DiagnosticLog,
                     extra_required: tuple[str, ...] = (),
                     entries: tuple[dt.DeviceEntry, ...] | None = None,
                     prefix: str = "") -> DeviceRegistry:
    """Discover, type-check, and enable frozen devices.

    `entries` defaults to the whole table for the configured cameras
    (`dt.devices_for`); a tower passes `dt.tower_devices(...)` and the vehicle
    `dt.VEHICLE_DEVICES`. Entry names carry the tower's `prefix`; the registry
    is keyed by the unprefixed frozen name.

    `extra_required` exists so a test can demand a name the world does not
    provide and observe the real startup failure path; it is never used by the
    normal acquisition path.
    """
    if entries is None:
        entries = dt.devices_for(config.cameras)
    present = [robot.getDeviceByIndex(index).getName() for index in range(robot.getNumberOfDevices())]
    devices: dict[str, Any] = {}

    for name in extra_required:
        if name not in present:
            raise DeviceError(
                f"Required device {name!r} is not present on this Robot. Devices found: "
                f"{sorted(present)}."
            )

    for entry in entries:
        occurrences = present.count(entry.name)
        if occurrences != 1:
            raise DeviceError(
                f"Frozen device {entry.name!r} ({entry.node_type}, frame {entry.frame}, configured "
                f"at {entry.config_file}:{entry.config_path}) must appear exactly once on this "
                f"Robot; found {occurrences}. Devices present: {sorted(present)}."
            )
        device = robot.getDevice(entry.name)
        if device is None:
            raise DeviceError(
                f"Frozen device {entry.name!r} is listed by the Robot but cannot be retrieved."
            )
        actual_type = device.getNodeType()
        expected_type = _resolve_node_type(entry)
        if actual_type != expected_type:
            raise DeviceError(
                f"Frozen device {entry.name!r} has Webots node type {actual_type}, expected "
                f"{expected_type} ({entry.node_type}). Renaming or retyping a frozen device "
                f"requires updating docs/reference/requirements.md §4 first."
            )
        devices[entry.name[len(prefix):]] = device

    registry = DeviceRegistry(devices=devices, config=config, prefix=prefix)
    _enable_sampling(registry, diagnostics)
    _verify_cameras(registry, diagnostics)
    return registry


def _enable_sampling(registry: DeviceRegistry, diagnostics: DiagnosticLog) -> None:
    """Enable each sampled device at its configured period and verify it took effect."""
    config = registry.config
    for name in registry.devices:
        entry = dt.DEVICES_BY_NAME[name]
        if entry.stream is None:
            continue
        period_ms = config.sampling_period_ms(entry.stream)
        device = registry.devices[entry.name]
        device.enable(period_ms)
        actual_ms = device.getSamplingPeriod()
        if actual_ms != period_ms:
            raise DeviceError(
                f"{registry.prefix + entry.name!r} reports a {actual_ms} ms sampling period after "
                f"enable({period_ms}); {entry.config_file}:{entry.config_path} requires {period_ms} ms."
            )
        diagnostics.record(0.0, entry.stream, EVENT_DEVICE_ENABLED,
                           f"{registry.prefix + entry.name} enabled at {period_ms} ms "
                           f"({config.steps_per_sample(entry.stream)} steps/sample)")


def _verify_cameras(registry: DeviceRegistry, diagnostics: DiagnosticLog) -> None:
    """Check resolution against configuration and apply each camera's initial FOV."""
    for name in registry.config.cameras:
        if name not in registry.devices:
            continue                        # the vehicle registry carries no cameras
        camera_config = registry.config.cameras[name]
        camera = registry.camera(name)
        width, height = camera.getWidth(), camera.getHeight()
        if (width, height) != (camera_config.width_px, camera_config.height_px):
            raise DeviceError(
                f"{name!r} is {width}x{height} in the world but "
                f"{camera_config.width_px}x{camera_config.height_px} in "
                f"config/sensors.yaml:cameras.{name}.resolution."
            )
        node_min, node_max = camera.getMinFov(), camera.getMaxFov()
        if camera_config.min_fov_rad < node_min - 1e-9 or camera_config.max_fov_rad > node_max + 1e-9:
            raise DeviceError(
                f"{name!r} node FOV bounds are "
                f"[{math.degrees(node_min):.3f}, {math.degrees(node_max):.3f}] deg, which do not "
                f"contain the configured envelope "
                f"[{math.degrees(camera_config.min_fov_rad):.3f}, "
                f"{math.degrees(camera_config.max_fov_rad):.3f}] deg."
            )
        camera.setFov(camera_config.initial_fov_rad)
        applied = camera.getFov()
        if not math.isclose(applied, camera_config.initial_fov_rad, abs_tol=1e-6):
            raise DeviceError(
                f"{name!r} did not accept its configured initial FOV of "
                f"{math.degrees(camera_config.initial_fov_rad):.3f} deg; the node reports "
                f"{math.degrees(applied):.3f} deg."
            )
        diagnostics.record(0.0, name, EVENT_DEVICE_ENABLED,
                           f"{width}x{height}, initial FOV {math.degrees(applied):.1f} deg, "
                           f"commandable={camera_config.fov_commandable}")
