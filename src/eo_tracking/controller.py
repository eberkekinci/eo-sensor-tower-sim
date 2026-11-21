"""Swappable track controller: tracker measurements in, pan/tilt rate demands out.

The tower validates every measurement, owns authority, offsets and expiry, and
keeps the safety layer downstream of whatever this controller returns. Users
replace the default PID by subclassing TrackController and naming their class
in config/tracking_control.json; see docs/reference/track-controller.md.
"""
from __future__ import annotations

import importlib
import json
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from types import MappingProxyType
from typing import Any, Callable, Mapping, Sequence

from . import motion
from .config import TrackingConfig
from .measurement import TrackingMeasurement
from .motion import GyroPoint

BUILTIN_CONTROLLERS = {'pid': 'eo_tracking.pid:TrackingPid'}


@dataclass(frozen=True, slots=True)
class CameraModel:
    """Frozen image size of one camera; FOV comes with each measurement."""
    camera_id: int
    width_px: int
    height_px: int


@dataclass(frozen=True)
class ControllerSetup:
    """Given once at construction."""
    settings: Mapping[str, Any]          # this controller's own JSON object
    tracking: TrackingConfig             # shared settings (gyro gap, ages, offsets, history)
    step_s: float                        # physics step
    cameras: Mapping[int, CameraModel]   # camera_id -> image size
    motor_max_rate_rad_s: tuple[float, float]  # pan, tilt rate envelope


@dataclass(frozen=True, slots=True)
class ControlInput:
    """Every physics step while the tower tracks a fresh, validated measurement."""
    now_s: float
    dt_s: float
    measurement: TrackingMeasurement
    joint_positions_rad: tuple[float, float]
    joint_rates_rad_s: tuple[float, float]     # differenced joint positions
    gyro: Sequence[GyroPoint]                  # payload gyro history, oldest first
    desired_angles_rad: tuple[float, float]    # operator aim offset as a bearing setpoint
    camera: CameraModel
    limit_shape: Callable[[tuple[float, float]], tuple[float, float]]  # joint-limit shaping


class ResetEvent(Enum):
    NEW_SOURCE = 'new_source'              # first measurement, or camera, FOV or gyro flag changed
    SETPOINT_CHANGED = 'setpoint_changed'  # operator image offset changed
    STOPPED = 'stopped'                    # clear or loss, STOP, authority change, controller failure
    EXPIRED = 'expired'                    # the held measurement became too old


@dataclass(frozen=True, slots=True)
class ControllerStatus:
    error_rad: tuple[float, float]   # pan, tilt residual in image angles
    saturated: bool                  # a downstream limit changed the demand


class TrackController:
    """Subclass, implement update() and reset(), and select the class in config.

    update() runs on the simulation thread every physics step (8 ms by default)
    while tracking; keeping it fast is the implementer's responsibility.
    """
    DIAGNOSTIC_FIELDS: tuple[str, ...] = ()   # names of diagnostics() values, in order

    # Geometry and latency-compensation helpers used by the default PID.
    ray_from_angles = staticmethod(motion.ray_from_angles)
    angles_from_ray = staticmethod(motion.angles_from_ray)
    camera_rotation = staticmethod(motion.camera_rotation)
    apparent_rates = staticmethod(motion.apparent_rates)
    joint_jacobian = staticmethod(motion.joint_jacobian)
    solve_rates = staticmethod(motion.solve_rates)

    def __init__(self, setup: ControllerSetup) -> None:
        self.setup = setup

    def update(self, inp: ControlInput) -> tuple[float, float]:
        """Return the pan and tilt joint-rate demand in rad/s."""
        raise NotImplementedError

    def reset(self, event: ResetEvent) -> None:
        raise NotImplementedError

    def status(self) -> ControllerStatus | None:
        """Optional: residual and saturation for OP1 status and diagnostic rows."""
        return None

    def diagnostics(self) -> Sequence[float]:
        """Optional: values named by DIAGNOSTIC_FIELDS; read only in debug runs."""
        return ()

    def loop_model(self) -> Mapping[str, Any] | None:
        """Optional: linear gains and filter constants for the tracking debugger."""
        return None


def camera_models(acquisition) -> dict[int, CameraModel]:
    from eo_acquisition.device_table import CAMERA_NAMES
    return {index: CameraModel(index, acquisition.cameras[name].width_px,
                               acquisition.cameras[name].height_px)
            for index, name in enumerate(CAMERA_NAMES, start=1)}


def controller_name(controller: TrackController) -> str:
    cls = type(controller)
    return f'{cls.__module__}:{cls.__qualname__}'


def resolve_controller_class(spec: str) -> type[TrackController]:
    """`pid` or `module:Class`; the class must subclass TrackController."""
    target = BUILTIN_CONTROLLERS.get(spec, spec)
    module_name, _, attribute = target.partition(':')
    if not module_name or not attribute:
        raise ValueError(f'tracking controller class {spec!r} is neither a built-in '
                         f'({", ".join(sorted(BUILTIN_CONTROLLERS))}) nor module:ClassName')
    try:
        module = importlib.import_module(module_name)
    except ImportError as error:
        raise ValueError(
            f'cannot import track controller module {module_name!r} ({error}); install the '
            'module in this checkout\'s environment (pip install -e) so the tower can import it'
        ) from error
    except Exception as error:
        raise ValueError(f'importing track controller module {module_name!r} failed: '
                         f'{type(error).__name__}: {error}') from error
    cls = getattr(module, attribute, None)
    if cls is None:
        raise ValueError(f'track controller module {module_name!r} has no {attribute!r}')
    if not isinstance(cls, type) or not issubclass(cls, TrackController) or cls is TrackController:
        raise ValueError(f'track controller {spec!r} must be a subclass of '
                         'eo_tracking.controller.TrackController')
    return cls


def load_controller_settings(root: Path, relative: str) -> Mapping[str, Any]:
    path = root / relative
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except OSError as error:
        raise ValueError(f'cannot read track controller settings {path}: {error}') from error
    except ValueError as error:
        raise ValueError(f'{path}: invalid JSON: {error}') from error
    if not isinstance(data, dict):
        raise ValueError(f'{path}: track controller settings must be a JSON object')
    return MappingProxyType(data)


def load_track_controller(root: Path, tracking: TrackingConfig, *, step_s: float,
                          cameras: Mapping[int, CameraModel],
                          motor_max_rate_rad_s: tuple[float, float]) -> TrackController:
    """Import, configure and construct the controller selected in tracking_control.json."""
    choice = tracking.controller
    cls = resolve_controller_class(choice.spec)
    setup = ControllerSetup(load_controller_settings(root, choice.settings), tracking, step_s,
                            MappingProxyType(dict(cameras)), tuple(motor_max_rate_rad_s))
    try:
        return cls(setup)
    except ValueError:
        raise
    except Exception as error:
        raise ValueError(f'track controller {choice.spec!r} failed to start: '
                         f'{type(error).__name__}: {error}') from error

