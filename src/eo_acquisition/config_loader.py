'Startup configuration parsing and validation for the acquisition layer.'

from __future__ import annotations

import math
import copy
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Final, Iterable, Mapping, Sequence

from . import device_table as dt
from .layout import (TOWERS_FILE, LayoutError, TowerSpec, VehicleLayout, build_layout,
                     translate_legacy_paths)
from .timing_profiles import (
    TIMING_PROFILES_FILE,
    TimingProfile,
    load_timing_profile,
    load_timing_profiles,
)

SENSORS_FILE: Final = "config/sensors.yaml"
#: Label of the pre-layout gimbal document that `VehicleLayout.legacy_documents`
#: rebuilds for one tower; messages naming it are translated into towers.yaml
#: paths by `translate_legacy_paths` before they reach the user.
GIMBAL_FILE: Final = "config/gimbal.yaml"
SIMULATION_FILE: Final = "config/simulation.yaml"


class ConfigError(ValueError):
    """Raised when configuration is missing, malformed, or self-inconsistent."""


def require_key(document: Mapping[str, Any], path: str, source: str, prefix: str = "") -> Any:
    """Fetch a dotted key, reporting the full path of the first missing level.

    `prefix` names the section `document` was already narrowed to, so an error
    always identifies the key from the top of the file rather than from
    wherever the caller happened to start.
    """
    node: Any = document
    walked: list[str] = [prefix] if prefix else []
    for key in path.split("."):
        walked.append(key)
        if not isinstance(node, Mapping) or key not in node:
            raise ConfigError(f"{source}: required key {'.'.join(walked)!r} is missing.")
        node = node[key]
    if node is None:
        raise ConfigError(f"{source}: key {'.'.join(walked)!r} is present but empty.")
    return node


def positive_int(value: Any, path: str, source: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ConfigError(f"{source}: {path} must be a positive integer, got {value!r}.")
    return value


def finite_float(value: Any, path: str, source: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{source}: {path} must be a number, got {value!r}.")
    number = float(value)
    if not math.isfinite(number):
        raise ConfigError(f"{source}: {path} must be finite, got {value!r}.")
    return number


@dataclass(frozen=True)
class CameraConfig:
    """One Camera node's frozen geometry and its configured FOV envelope."""

    name: str
    width_px: int
    height_px: int
    output: str                       # "rgb" | "grayscale_app_level"
    sampling_period_ms: int
    fov_presets_rad: tuple[float, ...]  # empty for the fixed-FOV camera
    initial_fov_rad: float
    min_fov_rad: float
    max_fov_rad: float
    fov_commandable: bool

    @property
    def produces_grayscale(self) -> bool:
        return self.output == "grayscale_app_level"

    @property
    def camera_id(self) -> int:
        """The wire-level camera id (1-based); camera `camN` has id N."""
        return dt.CAMERA_NAMES.index(self.name) + 1


@dataclass(frozen=True)
class FullImuConfig:
    """A full IMU: InertialUnit + Gyro + Accelerometer on one 8 ms stream."""

    stream: str
    frame: str
    sampling_period_ms: int
    inertial_name: str
    gyro_name: str
    accel_name: str


@dataclass(frozen=True)
class LrfConfig:
    name: str
    sampling_period_ms: int
    min_range_m: float
    max_range_m: float
    resolution_m: float


@dataclass(frozen=True)
class JointStateConfig:
    """The pan and tilt PositionSensors, read as one joint-state stream."""

    pan_sensor_name: str
    tilt_sensor_name: str
    sampling_period_ms: int


@dataclass(frozen=True)
class MotorConfig:
    name: str
    max_torque_nm: float
    max_velocity_rad_s: float
    # Configured command envelope; the low-level adapter validates against it.
    min_rate_rad_s: float
    max_rate_rad_s: float


@dataclass(frozen=True)
class AcquisitionConfig:
    'Everything the EO acquisition layer needs, already validated.'

    basic_time_step_ms: int
    random_seed: int
    cameras: dict[str, CameraConfig]
    payload_imu: FullImuConfig
    vehicle_imu: FullImuConfig
    lrf: LrfConfig
    joint_state: JointStateConfig
    pan_motor: MotorConfig
    tilt_motor: MotorConfig

    def sampling_period_ms(self, stream: str) -> int:
        """Configured sampling period of one native stream."""
        if stream in self.cameras:
            return self.cameras[stream].sampling_period_ms
        periods = {
            dt.STREAM_PAYLOAD_IMU: self.payload_imu.sampling_period_ms,
            dt.STREAM_VEHICLE_IMU: self.vehicle_imu.sampling_period_ms,
            dt.STREAM_LRF: self.lrf.sampling_period_ms,
            dt.STREAM_PAN_TILT: self.joint_state.sampling_period_ms,
        }
        try:
            return periods[stream]
        except KeyError:
            raise KeyError(f"{stream!r} is not a native sample stream.") from None

    @property
    def camera_period_ms(self) -> int:
        """The camera period the timing grid mirrors: the lowest-id carried camera's."""
        return next(iter(self.cameras.values())).sampling_period_ms

    def steps_per_sample(self, stream: str) -> int:
        return self.sampling_period_ms(stream) // self.basic_time_step_ms


def _camera_config(name: str, section: Mapping[str, Any], step_ms: int) -> CameraConfig:
    path = f"cameras.{name}"
    resolution = require_key(section, "resolution", SENSORS_FILE, path)
    if not isinstance(resolution, Sequence) or len(resolution) != 2:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.resolution must be [width, height], got {resolution!r}."
        )
    width = positive_int(resolution[0], f"{path}.resolution[0]", SENSORS_FILE)
    height = positive_int(resolution[1], f"{path}.resolution[1]", SENSORS_FILE)
    if (width, height) != dt.FROZEN_CAMERA_RESOLUTION_PX:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.resolution is {width}x{height}, but the frozen baseline "
            f"(docs/reference/requirements.md §2) is "
            f"{dt.FROZEN_CAMERA_RESOLUTION_PX[0]}x{dt.FROZEN_CAMERA_RESOLUTION_PX[1]}. "
            "Update docs/reference/requirements.md before changing it."
        )

    output = str(require_key(section, "output", SENSORS_FILE, path))
    if output not in {"rgb", "grayscale_app_level"}:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.output must be 'rgb' or 'grayscale_app_level', got {output!r}."
        )
    period_ms = positive_int(
        require_key(section, "sampling_period_ms", SENSORS_FILE, path),
        f"{path}.sampling_period_ms", SENSORS_FILE,
    )
    if period_ms % step_ms:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.sampling_period_ms ({period_ms} ms) is not a whole multiple "
            f"of {SIMULATION_FILE} simulation.basic_time_step_ms ({step_ms} ms)."
        )

    fov_path = f"{path}.fov_horizontal_deg"
    fov = require_key(section, "fov_horizontal_deg", SENSORS_FILE, path)
    min_deg = finite_float(require_key(fov, "min", SENSORS_FILE, fov_path), f"{fov_path}.min", SENSORS_FILE)
    max_deg = finite_float(require_key(fov, "max", SENSORS_FILE, fov_path), f"{fov_path}.max", SENSORS_FILE)
    if not 0.0 < min_deg < max_deg:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.fov_horizontal_deg needs 0 < min < max, got {min_deg} / {max_deg}."
        )
    commandable = bool(require_key(section, "fov_commandable", SENSORS_FILE, path))

    if commandable:
        presets = require_key(fov, "presets", SENSORS_FILE, fov_path)
        if not isinstance(presets, Sequence) or isinstance(presets, str) or not presets:
            raise ConfigError(
                f"{SENSORS_FILE}: {path}.fov_horizontal_deg.presets must be a non-empty list."
            )
        preset_degs = tuple(
            finite_float(value, f"{path}.fov_horizontal_deg.presets[{index}]", SENSORS_FILE)
            for index, value in enumerate(presets)
        )
        default_deg = finite_float(
            require_key(fov, "default", SENSORS_FILE, fov_path), f"{fov_path}.default", SENSORS_FILE
        )
        if default_deg not in preset_degs:
            raise ConfigError(
                f"{SENSORS_FILE}: {path}.fov_horizontal_deg.default ({default_deg}) is not one of "
                f"its presets {list(preset_degs)}."
            )
        initial_deg = default_deg
    else:
        # Camera 3: fixed for the whole run, so it has a single value and no presets.
        if "presets" in fov:
            raise ConfigError(
                f"{SENSORS_FILE}: {path} is not fov_commandable, so it must not declare presets."
            )
        preset_degs = ()
        initial_deg = finite_float(
            require_key(fov, "fixed", SENSORS_FILE, fov_path), f"{fov_path}.fixed", SENSORS_FILE
        )

    checked = [("default" if commandable else "fixed", initial_deg)]
    checked += [(f"presets[{index}]", deg) for index, deg in enumerate(preset_degs)]
    for key, value in checked:
        if not min_deg <= value <= max_deg:
            raise ConfigError(
                f"{SENSORS_FILE}: {fov_path}.{key} = {value} deg falls outside the configured "
                f"[{min_deg}, {max_deg}] deg envelope."
            )

    return CameraConfig(
        name=name,
        width_px=width,
        height_px=height,
        output=output,
        sampling_period_ms=period_ms,
        fov_presets_rad=tuple(math.radians(deg) for deg in preset_degs),
        initial_fov_rad=math.radians(initial_deg),
        min_fov_rad=math.radians(min_deg),
        max_fov_rad=math.radians(max_deg),
        fov_commandable=commandable,
    )


def _imu_config(key: str, stream: str, section: Mapping[str, Any], step_ms: int,
                expected_components: tuple[str, ...]) -> FullImuConfig:
    path = f"imus.{key}"
    period_ms = positive_int(
        require_key(section, "sampling_period_ms", SENSORS_FILE, path),
        f"{path}.sampling_period_ms", SENSORS_FILE,
    )
    if period_ms % step_ms:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.sampling_period_ms ({period_ms} ms) is not a whole multiple "
            f"of the {step_ms} ms simulation step."
        )
    components = require_key(section, "components", SENSORS_FILE, path)
    if tuple(components) != expected_components:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.components must be exactly the frozen names "
            f"{list(expected_components)} in order, got {list(components)}."
        )
    return FullImuConfig(
        stream=stream,
        frame=str(require_key(section, "frame", SENSORS_FILE, path)),
        sampling_period_ms=period_ms,
        inertial_name=expected_components[0],
        gyro_name=expected_components[1],
        accel_name=expected_components[2],
    )


def _lrf_config(section: Mapping[str, Any], step_ms: int) -> LrfConfig:
    path = f"lrf.{dt.LRF_NAME}"
    period_ms = positive_int(
        require_key(section, "sampling_period_ms", SENSORS_FILE, path),
        f"{path}.sampling_period_ms", SENSORS_FILE,
    )
    if period_ms % step_ms:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.sampling_period_ms ({period_ms} ms) is not a whole multiple "
            f"of the {step_ms} ms simulation step."
        )
    range_m = require_key(section, "range_m", SENSORS_FILE, path)
    if not isinstance(range_m, Sequence) or len(range_m) != 2:
        raise ConfigError(f"{SENSORS_FILE}: {path}.range_m must be [min, max], got {range_m!r}.")
    min_range = finite_float(range_m[0], f"{path}.range_m[0]", SENSORS_FILE)
    max_range = finite_float(range_m[1], f"{path}.range_m[1]", SENSORS_FILE)
    if not 0.0 <= min_range < max_range:
        raise ConfigError(
            f"{SENSORS_FILE}: {path}.range_m needs 0 <= min < max, got {min_range} / {max_range}."
        )
    return LrfConfig(
        name=dt.LRF_NAME,
        sampling_period_ms=period_ms,
        min_range_m=min_range,
        max_range_m=max_range,
        resolution_m=finite_float(
            require_key(section, "resolution_m", SENSORS_FILE, path), f"{path}.resolution_m", SENSORS_FILE
        ),
    )


def _joint_state_config(section: Mapping[str, Any], step_ms: int) -> JointStateConfig:
    periods = []
    for name in (dt.PAN_POSITION_SENSOR, dt.TILT_POSITION_SENSOR):
        path = f"position_sensors.{name}"
        entry = require_key(section, name, SENSORS_FILE, "position_sensors")
        period_ms = positive_int(
            require_key(entry, "sampling_period_ms", SENSORS_FILE, path),
            f"{path}.sampling_period_ms", SENSORS_FILE,
        )
        if period_ms % step_ms:
            raise ConfigError(
                f"{SENSORS_FILE}: {path}.sampling_period_ms ({period_ms} ms) is not a whole "
                f"multiple of the {step_ms} ms simulation step."
            )
        periods.append(period_ms)
    if periods[0] != periods[1]:
        raise ConfigError(
            f"{SENSORS_FILE}: pan and tilt position sensors form one joint-state stream and must "
            f"share a sampling period, got {periods[0]} ms and {periods[1]} ms."
        )
    return JointStateConfig(dt.PAN_POSITION_SENSOR, dt.TILT_POSITION_SENSOR, periods[0])


def _motor_config(name: str, motors: Mapping[str, Any], ranges: Mapping[str, Any],
                  range_key: str) -> MotorConfig:
    path = f"gimbal.motors.{name}"
    section = require_key(motors, name, GIMBAL_FILE, "gimbal.motors")
    max_velocity = finite_float(
        require_key(section, "max_velocity_rad_s", GIMBAL_FILE, path),
        f"{path}.max_velocity_rad_s", GIMBAL_FILE,
    )
    if max_velocity <= 0.0:
        raise ConfigError(f"{GIMBAL_FILE}: {path}.max_velocity_rad_s must be positive.")
    rate_path = f"gimbal.rate_command_range.{range_key}"
    rate_range = require_key(ranges, range_key, GIMBAL_FILE, "gimbal.rate_command_range")
    if not isinstance(rate_range, Sequence) or len(rate_range) != 2:
        raise ConfigError(f"{GIMBAL_FILE}: {rate_path} must be [min, max], got {rate_range!r}.")
    min_rate = finite_float(rate_range[0], f"{rate_path}[0]", GIMBAL_FILE)
    max_rate = finite_float(rate_range[1], f"{rate_path}[1]", GIMBAL_FILE)
    if not min_rate < 0.0 < max_rate:
        raise ConfigError(
            f"{GIMBAL_FILE}: {rate_path} must straddle zero as [negative, positive], "
            f"got {min_rate} / {max_rate}."
        )
    if max(abs(min_rate), abs(max_rate)) > max_velocity:
        raise ConfigError(
            f"{GIMBAL_FILE}: {rate_path} = [{min_rate}, {max_rate}] rad/s exceeds "
            f"{path}.max_velocity_rad_s = {max_velocity} rad/s; a commandable rate the motor "
            "cannot reach would silently saturate."
        )
    return MotorConfig(
        name=name,
        max_torque_nm=finite_float(
            require_key(section, "max_torque_nm", GIMBAL_FILE, path), f"{path}.max_torque_nm", GIMBAL_FILE
        ),
        max_velocity_rad_s=max_velocity,
        min_rate_rad_s=min_rate,
        max_rate_rad_s=max_rate,
    )


def _read_mapping(project_root: Path, relative: str) -> Mapping[str, Any]:
    import yaml  # imported lazily so the dataclasses stay dependency-free

    path = project_root / relative
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError as error:
        raise ConfigError(f"Missing configuration file: {path}") from error
    try:
        document = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ConfigError(f"{relative} is not valid YAML: {error}") from error
    if not isinstance(document, Mapping):
        raise ConfigError(f"{relative} must contain a YAML mapping at the top level.")
    return document


def load_layout(project_root: Path) -> VehicleLayout:
    """Read and validate config/towers.yaml and the camera catalog in config/sensors.yaml."""
    try:
        return build_layout(_read_mapping(project_root, TOWERS_FILE),
                            _read_mapping(project_root, SENSORS_FILE))
    except LayoutError as error:
        raise ConfigError(str(error)) from error


def require_cameras(project_root: Path, names: Iterable[str], user: str) -> None:
    """Refuse clearly when `user` (a script or scenario) needs cameras no tower carries."""
    layout = load_layout(project_root)
    carried = layout.placed_cameras()
    missing = [name for name in names if name not in carried]
    if missing:
        raise ConfigError(
            f"{user} needs {', '.join(missing)}, but the towers in {TOWERS_FILE} carry "
            f"{', '.join(carried)}. Add the camera to a tower or use a script that fits this layout.")


def camera_tower(project_root: Path, names: Sequence[str], user: str) -> TowerSpec:
    """The tower that carries every camera in `names` (tools that measure on one
    tower's cameras use that tower); ConfigError when no single tower does."""
    layout = load_layout(project_root)
    for spec in layout.towers:
        if all(name in spec.cameras for name in names):
            return spec
    carried = "; ".join(f"{spec.name} carries {', '.join(spec.cameras)}" for spec in layout.towers)
    raise ConfigError(
        f"{user} needs {', '.join(names)} on one tower, but in {TOWERS_FILE} {carried}. Put "
        f"{'them' if len(names) > 1 else 'it'} on one tower or use a script that fits this layout.")


def select_tower(layout: VehicleLayout, tower: str | None) -> TowerSpec:
    """The named tower, or the layout's only tower when `tower` is None."""
    if tower is None:
        try:
            return layout.only_tower()
        except LayoutError as error:
            raise ConfigError(str(error)) from error
    for spec in layout.towers:
        if spec.name == tower:
            return spec
    raise ConfigError(f"{TOWERS_FILE}: towers has no tower {tower!r}; "
                      f"towers are {[spec.name for spec in layout.towers]}.")


def load_documents(project_root: Path, tower: str | None = None) -> tuple[dict, dict, dict]:
    """`(sensors, gimbal, simulation)` for one tower (the layout's only tower by
    default), in the pre-layout document shapes the builders read
    (`VehicleLayout.legacy_documents`)."""
    layout = load_layout(project_root)
    sensors, gimbal = layout.legacy_documents(select_tower(layout, tower))
    return sensors, gimbal, dict(_read_mapping(project_root, SIMULATION_FILE))


def build_config(sensors: Mapping[str, Any], gimbal: Mapping[str, Any],
                 simulation: Mapping[str, Any]) -> AcquisitionConfig:
    """Validate already-parsed documents into one typed configuration object."""
    step_ms = positive_int(
        require_key(simulation, "simulation.basic_time_step_ms", SIMULATION_FILE),
        "simulation.basic_time_step_ms", SIMULATION_FILE,
    )
    seed = require_key(simulation, "simulation.random_seed", SIMULATION_FILE)
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ConfigError(f"{SIMULATION_FILE}: simulation.random_seed must be an integer.")

    # The cameras one tower carries: one to three of the frozen names, in id order.
    camera_sections = require_key(sensors, "cameras", SENSORS_FILE)
    names = tuple(camera_sections)
    if not names or names != tuple(name for name in dt.CAMERA_NAMES if name in camera_sections):
        raise ConfigError(
            f"{SENSORS_FILE}: cameras must be one to three of the frozen names {list(dt.CAMERA_NAMES)} "
            f"in that order, got {list(camera_sections)}."
        )
    cameras = {
        name: _camera_config(name, require_key(camera_sections, name, SENSORS_FILE, "cameras"), step_ms)
        for name in names
    }
    if dt.STREAM_CAM3 in cameras and cameras[dt.STREAM_CAM3].fov_commandable:
        raise ConfigError(
            f"{SENSORS_FILE}: cameras.{dt.STREAM_CAM3}.fov_commandable must be false; Camera 3 FOV "
            "is fixed during a run (docs/reference/requirements.md §2)."
        )

    imus = require_key(sensors, "imus", SENSORS_FILE)
    payload = _imu_config("payload_imu", dt.STREAM_PAYLOAD_IMU,
                          require_key(imus, "payload_imu", SENSORS_FILE, "imus"), step_ms,
                          dt.PAYLOAD_IMU_COMPONENTS)
    vehicle = _imu_config("vehicle_imu", dt.STREAM_VEHICLE_IMU,
                          require_key(imus, "vehicle_imu", SENSORS_FILE, "imus"), step_ms,
                          dt.VEHICLE_IMU_COMPONENTS)

    config = AcquisitionConfig(
        basic_time_step_ms=step_ms,
        random_seed=seed,
        cameras=cameras,
        payload_imu=payload,
        vehicle_imu=vehicle,
        lrf=_lrf_config(require_key(sensors, f"lrf.{dt.LRF_NAME}", SENSORS_FILE), step_ms),
        joint_state=_joint_state_config(require_key(sensors, "position_sensors", SENSORS_FILE), step_ms),
        pan_motor=_motor_config(dt.PAN_MOTOR, require_key(gimbal, "gimbal.motors", GIMBAL_FILE),
                                require_key(gimbal, "gimbal.rate_command_range", GIMBAL_FILE),
                                "pan_rate_rad_s"),
        tilt_motor=_motor_config(dt.TILT_MOTOR, require_key(gimbal, "gimbal.motors", GIMBAL_FILE),
                                 require_key(gimbal, "gimbal.rate_command_range", GIMBAL_FILE),
                                 "tilt_rate_rad_s"),
    )
    _check_timing_grid_mirror(config, simulation)
    return config


def _check_timing_grid_mirror(config: AcquisitionConfig, simulation: Mapping[str, Any]) -> None:
    """`simulation.yaml`'s timing_grid mirrors sensors.yaml and must not drift.

    The authoritative per-device periods live in `sensors.yaml`; `timing_grid`
    exists so the world time-step derivation is readable in one place. A silent
    disagreement between the two would make the derived step multipliers wrong.
    """
    grid = require_key(simulation, "timing_grid", SIMULATION_FILE)
    mirrored = {
        "imu_period_ms": config.payload_imu.sampling_period_ms,
        "position_sensor_period_ms": config.joint_state.sampling_period_ms,
        "camera_period_ms": config.camera_period_ms,
        "lrf_period_ms": config.lrf.sampling_period_ms,
    }
    for key, authoritative in mirrored.items():
        mirror = require_key(grid, key, SIMULATION_FILE, "timing_grid")
        if mirror != authoritative:
            raise ConfigError(
                f"{SIMULATION_FILE}: timing_grid.{key} = {mirror} ms disagrees with the "
                f"authoritative {SENSORS_FILE} value of {authoritative} ms."
            )
    base_rate = require_key(grid, "base_rate_hz", SIMULATION_FILE, "timing_grid")
    expected_rate = 1000 // config.basic_time_step_ms
    if base_rate != expected_rate:
        raise ConfigError(
            f"{SIMULATION_FILE}: timing_grid.base_rate_hz = {base_rate} disagrees with "
            f"1000 / basic_time_step_ms = {expected_rate}."
        )
    if config.vehicle_imu.sampling_period_ms != config.payload_imu.sampling_period_ms:
        raise ConfigError(
            f"{SENSORS_FILE}: the two IMUs use different sampling periods "
            f"({config.payload_imu.sampling_period_ms} / {config.vehicle_imu.sampling_period_ms} ms) "
            f"but {SIMULATION_FILE} timing_grid mirrors a single imu_period_ms."
        )


def _assert_default_timing_matches_sources(
    profile: TimingProfile, config: AcquisitionConfig
) -> None:
    """Keep the selectable default identical to the frozen source documents."""
    actual = {
        "basic_time_step_ms": config.basic_time_step_ms,
        "camera_period_ms": config.camera_period_ms,
        "imu_period_ms": config.payload_imu.sampling_period_ms,
        "position_sensor_period_ms": config.joint_state.sampling_period_ms,
        "lrf_period_ms": config.lrf.sampling_period_ms,
    }
    for key, value in actual.items():
        expected = getattr(profile, key)
        if value != expected:
            raise ConfigError(
                f"{TIMING_PROFILES_FILE}: default profile {profile.name!r} declares "
                f"{key}={expected}, but the baseline source configuration declares {value}. "
                "Update the authoritative baseline and its profile together."
            )


def _apply_timing_profile(
    sensors: Mapping[str, Any], gimbal: Mapping[str, Any],
    simulation: Mapping[str, Any], profile: TimingProfile,
) -> tuple[dict, dict, dict]:
    """Return private document copies with only timing-grid values overlaid."""
    sensor_copy = copy.deepcopy(sensors)
    gimbal_copy = copy.deepcopy(gimbal)
    simulation_copy = copy.deepcopy(simulation)
    simulation_copy["simulation"]["basic_time_step_ms"] = profile.basic_time_step_ms
    simulation_copy["timing_grid"].update({
        "base_rate_hz": 1000 // profile.basic_time_step_ms,
        "imu_period_ms": profile.imu_period_ms,
        "position_sensor_period_ms": profile.position_sensor_period_ms,
        "camera_period_ms": profile.camera_period_ms,
        "lrf_period_ms": profile.lrf_period_ms,
    })
    for camera in sensor_copy["cameras"].values():
        camera["sampling_period_ms"] = profile.camera_period_ms
    for imu in sensor_copy["imus"].values():
        imu["sampling_period_ms"] = profile.imu_period_ms
    sensor_copy["lrf"][dt.LRF_NAME]["sampling_period_ms"] = profile.lrf_period_ms
    for sensor in sensor_copy["position_sensors"].values():
        sensor["sampling_period_ms"] = profile.position_sensor_period_ms
    return sensor_copy, gimbal_copy, simulation_copy


def load_acquisition_config(
    project_root: Path, timing_profile_name: str | None = None, tower: str | None = None
) -> AcquisitionConfig:
    """Read, profile, and validate the acquisition configuration from `config/`.

    The baseline documents are validated before an overlay is applied. This
    prevents the opt-in profile from masking an accidental edit to the frozen
    25 fps configuration.
    """
    spec = select_tower(load_layout(project_root), tower)
    documents = load_documents(project_root, spec.name)
    try:
        baseline = build_config(*documents)
        default_name, _ = load_timing_profiles(project_root)
        default_profile = load_timing_profile(project_root, default_name)
        _assert_default_timing_matches_sources(default_profile, baseline)
        selected = load_timing_profile(project_root, timing_profile_name)
        if selected.name == default_name:
            return baseline
        return build_config(*_apply_timing_profile(*documents, selected))
    except ConfigError as error:
        raise ConfigError(translate_legacy_paths(str(error), spec)) from error


def load_tower_acquisitions(project_root: Path,
                            timing_profile_name: str | None = None) -> dict[str, AcquisitionConfig]:
    """Every tower's acquisition configuration by tower name, in layout order. The
    first tower's also answers vehicle-wide questions (step, vehicle IMU, timing grid)."""
    return {spec.name: load_acquisition_config(project_root, timing_profile_name, spec.name)
            for spec in load_layout(project_root).towers}


def carried_cameras(acquisitions: Mapping[str, AcquisitionConfig]) -> dict[str, CameraConfig]:
    """Every carried camera by name, across the towers' acquisition configurations."""
    return {name: camera for acquisition in acquisitions.values()
            for name, camera in acquisition.cameras.items()}
