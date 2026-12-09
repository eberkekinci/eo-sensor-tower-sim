'Frozen device-name table for the EO sensor tower (docs/reference/requirements.md §4).'

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Final, Iterable


# --- Stream identifiers -------------------------------------------------
# A "stream" is one independently timestamped and sequence-numbered sample
# path. A full IMU is three Webots devices but one 125 Hz stream, and the
# pan/tilt pair is two devices but one 125 Hz joint-state stream.
STREAM_CAM1: Final = "cam1"
STREAM_CAM2: Final = "cam2"
STREAM_CAM3: Final = "cam3"
STREAM_PAYLOAD_IMU: Final = "payload_imu"
STREAM_VEHICLE_IMU: Final = "vehicle_imu"
STREAM_LRF: Final = "lrf_range"
STREAM_PAN_TILT: Final = "pan_tilt_state"
# The optional interpolation stage never reuses a native stream name, so a
# consumer can never mistake an interpolated sample for a measured one.
STREAM_PAN_TILT_INTERPOLATED: Final = "pan_tilt_state_interpolated"

NATIVE_STREAMS: Final = (
    STREAM_CAM1, STREAM_CAM2, STREAM_CAM3,
    STREAM_PAYLOAD_IMU, STREAM_VEHICLE_IMU,
    STREAM_LRF, STREAM_PAN_TILT,
)

# Frozen baseline resolution (docs/reference/requirements.md §2). Config must agree with
# it and the discovered Camera nodes must agree with config.
FROZEN_CAMERA_RESOLUTION_PX: Final = (640, 512)


@dataclass(frozen=True)
class DeviceEntry:
    """One frozen Webots device and where its configuration lives."""

    name: str
    node_type: str          # Webots node type name, e.g. "Camera"
    frame: str              # docs/reference/frames-and-units.md frame that carries the device
    stream: str | None      # sample stream it feeds; None for actuators
    config_path: str        # dotted path inside its YAML file
    config_file: str        # repository-relative configuration file


CAMERA_NAMES: Final = (STREAM_CAM1, STREAM_CAM2, STREAM_CAM3)
PAYLOAD_IMU_COMPONENTS: Final = (
    "payload_imu_inertial", "payload_imu_gyro", "payload_imu_accel",
)
VEHICLE_IMU_COMPONENTS: Final = (
    "vehicle_imu_inertial", "vehicle_imu_gyro", "vehicle_imu_accel",
)
LRF_NAME: Final = "lrf_range"
PAN_POSITION_SENSOR: Final = "pan_position_sensor"
TILT_POSITION_SENSOR: Final = "tilt_position_sensor"
PAN_MOTOR: Final = "pan_motor"
TILT_MOTOR: Final = "tilt_motor"

DEVICES: Final = (
    DeviceEntry(STREAM_CAM1, "Camera", "sensor_head", STREAM_CAM1,
                "cameras.cam1", "config/sensors.yaml"),
    DeviceEntry(STREAM_CAM2, "Camera", "sensor_head", STREAM_CAM2,
                "cameras.cam2", "config/sensors.yaml"),
    DeviceEntry(STREAM_CAM3, "Camera", "sensor_head", STREAM_CAM3,
                "cameras.cam3", "config/sensors.yaml"),
    DeviceEntry("payload_imu_inertial", "InertialUnit", "sensor_head", STREAM_PAYLOAD_IMU,
                "tower_types.<type>.sensors.payload_imu", "config/towers.yaml"),
    DeviceEntry("payload_imu_gyro", "Gyro", "sensor_head", STREAM_PAYLOAD_IMU,
                "tower_types.<type>.sensors.payload_imu", "config/towers.yaml"),
    DeviceEntry("payload_imu_accel", "Accelerometer", "sensor_head", STREAM_PAYLOAD_IMU,
                "tower_types.<type>.sensors.payload_imu", "config/towers.yaml"),
    DeviceEntry("vehicle_imu_inertial", "InertialUnit", "vehicle", STREAM_VEHICLE_IMU,
                "imus.vehicle_imu", "config/sensors.yaml"),
    DeviceEntry("vehicle_imu_gyro", "Gyro", "vehicle", STREAM_VEHICLE_IMU,
                "imus.vehicle_imu", "config/sensors.yaml"),
    DeviceEntry("vehicle_imu_accel", "Accelerometer", "vehicle", STREAM_VEHICLE_IMU,
                "imus.vehicle_imu", "config/sensors.yaml"),
    DeviceEntry(LRF_NAME, "DistanceSensor", "sensor_head", STREAM_LRF,
                "tower_types.<type>.sensors.lrf_range", "config/towers.yaml"),
    DeviceEntry(PAN_POSITION_SENSOR, "PositionSensor", "pan", STREAM_PAN_TILT,
                "tower_types.<type>.sensors.pan_position_sensor", "config/towers.yaml"),
    DeviceEntry(TILT_POSITION_SENSOR, "PositionSensor", "tilt", STREAM_PAN_TILT,
                "tower_types.<type>.sensors.tilt_position_sensor", "config/towers.yaml"),
    DeviceEntry(PAN_MOTOR, "RotationalMotor", "pan", None,
                "tower_types.<type>.motors.pan_motor", "config/towers.yaml"),
    DeviceEntry(TILT_MOTOR, "RotationalMotor", "tilt", None,
                "tower_types.<type>.motors.tilt_motor", "config/towers.yaml"),
)

DEVICES_BY_NAME: Final = {entry.name: entry for entry in DEVICES}
#: Devices on the vehicle itself, shared by every tower: the vehicle IMU.
VEHICLE_DEVICES: Final = tuple(entry for entry in DEVICES if entry.frame == "vehicle")


def devices_for(cameras: Iterable[str]) -> tuple[DeviceEntry, ...]:
    """The whole table for one tower carrying `cameras`, plus the vehicle devices.

    Today's order; with all three cameras it is exactly `DEVICES`.
    """
    carried = set(cameras)
    return tuple(entry for entry in DEVICES if entry.node_type != "Camera" or entry.name in carried)


def tower_devices(cameras: Iterable[str], prefix: str = "") -> tuple[DeviceEntry, ...]:
    """One tower's devices: the cameras it carries, payload IMU, LRF, position
    sensors and motors. Device names carry the tower's `prefix` ("" in port block 0)."""
    return tuple(replace(entry, name=prefix + entry.name) for entry in devices_for(cameras)
                 if entry.frame != "vehicle")


def tower_stream(stream: str, prefix: str) -> str:
    """A tower's internal stream key. Cameras keep their names (a camera sits on one
    tower); every other tower stream carries the tower's prefix ("" in port block 0).
    The wire keeps the plain names: the port block identifies the tower."""
    return stream if stream in CAMERA_NAMES else prefix + stream


def entry_for(name: str) -> DeviceEntry:
    """Look one frozen device up, failing with the list of legal names."""
    try:
        return DEVICES_BY_NAME[name]
    except KeyError:
        raise KeyError(
            f"{name!r} is not a frozen device name. Legal names: "
            f"{', '.join(sorted(DEVICES_BY_NAME))}."
        ) from None


def devices_for_stream(stream: str) -> tuple[DeviceEntry, ...]:
    """Every frozen device that feeds one sample stream."""
    return tuple(entry for entry in DEVICES if entry.stream == stream)
