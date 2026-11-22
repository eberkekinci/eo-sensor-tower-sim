"""Strict shared tracking configuration (measurement projection, tower freshness, offsets).

The track controller's own settings live in the file named by its `controller`
block and are validated by the controller itself (see eo_tracking.controller).
"""
from __future__ import annotations
import json
import math
import os
from dataclasses import dataclass, fields, replace
from pathlib import Path, PureWindowsPath
from typing import Mapping

#: run_example.py --track-controller / --track-controller-settings reach the tower
#: process through these variables; the tower applies them over tracking_control.json.
CONTROLLER_CLASS_ENV = 'EO_TRACK_CONTROLLER'
CONTROLLER_SETTINGS_ENV = 'EO_TRACK_CONTROLLER_SETTINGS'

@dataclass(frozen=True)
class ControllerChoice:
    spec: str       # "pid" or "module:Class"
    settings: str   # project-relative JSON file with the controller's own settings

@dataclass(frozen=True)
class TrackingConfig:
    gyro_initial_enabled: bool
    measurement_codec: str
    controller: ControllerChoice
    offset_step_px: float
    offset_fast_step_px: float
    offset_bound_fraction: float
    max_measurement_age_s: float
    max_feedforward_interval_s: float
    max_feedforward_deg_s: float
    gyro_history_capacity: int
    gyro_max_gap_s: float
    diagnostic_capacity: int

def is_project_relative(path: str) -> bool:
    windows = PureWindowsPath(path)
    return not (Path(path).is_absolute() or windows.is_absolute() or windows.drive
                or path.startswith(('/', '\\')))

def _controller_choice(path: Path, value) -> ControllerChoice:
    if not isinstance(value, dict) or set(value) != {'class', 'settings'}:
        raise ValueError(f'{path}: controller requires exactly "class" and "settings"')
    for key in ('class', 'settings'):
        if not isinstance(value[key], str) or not value[key].strip():
            raise ValueError(f'{path}: controller.{key} must be a non-empty string')
    if not is_project_relative(value['settings']):
        raise ValueError(f'{path}: controller.settings must be a project-relative path')
    return ControllerChoice(value['class'], value['settings'])

def load_tracking_config(root: Path) -> TrackingConfig:
    path = root / 'config/tracking_control.json'
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or set(data) != {f.name for f in fields(TrackingConfig)}:
        raise ValueError(f'{path}: missing or unknown tracking control keys')
    if not isinstance(data['measurement_codec'], str) or not data['measurement_codec']:
        raise ValueError(f'{path}: measurement_codec must be a non-empty string')
    for name, value in data.items():
        if name == 'gyro_initial_enabled':
            if type(value) is not bool:
                raise ValueError(f'{path}: gyro_initial_enabled requires boolean')
            continue
        if name in ('measurement_codec', 'controller'):
            continue
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{path}: {name} must be finite and positive')
    for name in ('gyro_history_capacity', 'diagnostic_capacity'):
        if type(data[name]) is not int or not 2 <= data[name] <= 100000:
            raise ValueError(f'{path}: invalid {name}')
    if not 0 < data['offset_bound_fraction'] < 0.5:
        raise ValueError(f'{path}: offset_bound_fraction must be between zero and 0.5')
    if data['offset_fast_step_px'] < data['offset_step_px']:
        raise ValueError(f'{path}: offset_fast_step_px must be >= offset_step_px')
    data['controller'] = _controller_choice(path, data['controller'])
    return TrackingConfig(**data)


def same_controller_class(a: str, b: str) -> bool:
    """True when two controller specs name the same class (`pid` is an alias)."""
    from .controller import BUILTIN_CONTROLLERS
    return BUILTIN_CONTROLLERS.get(a, a) == BUILTIN_CONTROLLERS.get(b, b)


def with_controller(config: TrackingConfig, spec: str | None,
                    settings: str | None) -> TrackingConfig:
    """Select another controller class and/or settings file for one run.

    `settings` may be project-relative or absolute. A class other than the
    configured one needs its own settings file: the configured settings belong
    to the configured class.
    """
    if spec is None and settings is None:
        return config
    if spec is not None and (not isinstance(spec, str) or not spec.strip()):
        raise ValueError('track controller class must be a non-empty string')
    if settings is not None and (not isinstance(settings, str) or not settings.strip()):
        raise ValueError('track controller settings must be a non-empty path')
    spec = spec if spec is not None else config.controller.spec
    if settings is None:
        if not same_controller_class(spec, config.controller.spec):
            raise ValueError(f'track controller {spec!r} differs from the configured '
                             f'{config.controller.spec!r}; give its settings file too '
                             '(--track-controller-settings)')
        settings = config.controller.settings
    return replace(config, controller=ControllerChoice(spec, settings))


def controller_from_environment(config: TrackingConfig,
                                environ: Mapping[str, str] = os.environ) -> TrackingConfig:
    """Apply the launcher's per-run controller choice (the tower process only)."""
    spec = environ.get(CONTROLLER_CLASS_ENV) or None
    settings = environ.get(CONTROLLER_SETTINGS_ENV) or None
    return with_controller(config, spec, settings)
