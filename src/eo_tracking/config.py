"""Strict configuration for the shared measurement projection and tower PID."""
from __future__ import annotations
import json
import math
from dataclasses import dataclass, fields
from pathlib import Path

@dataclass(frozen=True)
class TrackingConfig:
    gyro_initial_enabled: bool
    input_mode: str
    measurement_codec: str
    kp: tuple[float, float]
    ki: tuple[float, float]
    kd: tuple[float, float]
    integral_limit_rad_s: float
    derivative_filter_s: float
    feedforward_filter_s: float
    max_rate_rad_s: tuple[float, float]
    max_acceleration_rad_s2: tuple[float, float]
    deadband_px: float
    offset_step_px: float
    offset_fast_step_px: float
    offset_bound_fraction: float
    max_measurement_age_s: float
    max_feedforward_interval_s: float
    max_feedforward_deg_s: float
    gyro_history_capacity: int
    gyro_max_gap_s: float
    jacobian_min_determinant: float
    diagnostic_capacity: int

def load_tracking_config(root: Path) -> TrackingConfig:
    path = root / 'config/tracking_control.json'
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or set(data) != {f.name for f in fields(TrackingConfig)}:
        raise ValueError(f'{path}: missing or unknown tracking control keys')
    if data['input_mode'] not in ('measurements', 'rates'):
        raise ValueError(f'{path}: input_mode must be measurements or rates')
    if not isinstance(data['measurement_codec'], str) or not data['measurement_codec']:
        raise ValueError(f'{path}: measurement_codec must be a non-empty string')
    pairs = ('kp', 'ki', 'kd', 'max_rate_rad_s', 'max_acceleration_rad_s2')
    for name, value in data.items():
        if name == 'gyro_initial_enabled':
            if type(value) is not bool:
                raise ValueError(f'{path}: gyro_initial_enabled requires boolean')
            continue
        if name in ('input_mode', 'measurement_codec'):
            continue
        values = value if name in pairs else [value]
        if not isinstance(values, list) or (name in pairs and len(values) != 2):
            raise ValueError(f'{path}: {name} requires two numbers')
        for item in values:
            if type(item) not in (int, float) or not math.isfinite(item) or item < 0:
                raise ValueError(f'{path}: {name} must be finite and nonnegative')
            if name not in ('ki', 'kd', 'deadband_px') and item == 0:
                raise ValueError(f'{path}: {name} must be positive')
    for name in ('gyro_history_capacity', 'diagnostic_capacity'):
        if type(data[name]) is not int or not 2 <= data[name] <= 100000:
            raise ValueError(f'{path}: invalid {name}')
    if not 0 < data['offset_bound_fraction'] < 0.5:
        raise ValueError(f'{path}: offset_bound_fraction must be between zero and 0.5')
    if data['offset_fast_step_px'] < data['offset_step_px']:
        raise ValueError(f'{path}: offset_fast_step_px must be >= offset_step_px')
    for name in pairs:
        data[name] = tuple(data[name])
    return TrackingConfig(**data)
