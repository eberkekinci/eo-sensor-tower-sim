"""EOM2 v1: tracking measurements, never motor-rate commands."""
from __future__ import annotations
import json
import math
import importlib
from dataclasses import asdict, dataclass, fields
from typing import Protocol

VERSION = 'EOM2'
TRACKER_VERSION = 'eo-measurement-interface-v1'

@dataclass(frozen=True)
class TrackingMeasurement:
    seq: int
    frame_seq: int
    sim_time_ns: int
    camera_id: int
    horizontal_fov_rad: float
    tracking_valid: bool
    feedforward_valid: bool
    gyro_enabled: bool
    position_error_x: float
    position_error_y: float
    speed_feedforward_x: float
    speed_feedforward_y: float
    received_s: float = 0.0  # local only; never encoded or trusted from sender

def decode(data: bytes) -> TrackingMeasurement:
    try:
        values = json.loads(data)
    except (ValueError, UnicodeError) as error:
        raise ValueError('invalid EOM2 JSON') from error
    expected = {f.name for f in fields(TrackingMeasurement)} - {'received_s'}
    if not isinstance(values, dict) or set(values) != expected | {'protocol'} or values['protocol'] != VERSION:
        raise ValueError('EOM2 has missing/unknown fields or wrong version')
    values.pop('protocol')
    for key in ('seq', 'frame_seq', 'sim_time_ns', 'camera_id'):
        if type(values[key]) is not int or not 0 <= values[key] < 2**63:
            raise ValueError(f'EOM2 {key} must be a nonnegative int64')
    if values['camera_id'] not in (1,2,3):
        raise ValueError('EOM2 camera_id must be 1..3')
    for key in ('tracking_valid', 'feedforward_valid', 'gyro_enabled'):
        if type(values[key]) is not bool:
            raise ValueError(f'EOM2 {key} must be boolean')
    for key in ('horizontal_fov_rad', 'position_error_x', 'position_error_y',
                'speed_feedforward_x', 'speed_feedforward_y'):
        if type(values[key]) not in (int, float) or not math.isfinite(values[key]):
            raise ValueError(f'EOM2 {key} must be finite')
    if not 0 < values['horizontal_fov_rad'] < math.pi:
        raise ValueError('EOM2 FOV must be within (0, pi) radians')
    if not values['feedforward_valid'] and any(values[key] != 0 for key in ('speed_feedforward_x', 'speed_feedforward_y')):
        raise ValueError('unavailable feedforward must be zero')
    return TrackingMeasurement(**values)

def encode(measurement: TrackingMeasurement) -> bytes:
    values = asdict(measurement)
    values.pop('received_s')
    data = json.dumps({'protocol': VERSION, **values}, allow_nan=False, separators=(',', ':')).encode('ascii')
    decode(data)
    return data


class MeasurementCodec(Protocol):
    def decode(self, data: bytes) -> TrackingMeasurement: ...
    def encode(self, measurement: TrackingMeasurement) -> bytes: ...


class Eom2Codec:
    """JSON measurement packet used by the documented tracker interface."""

    decode = staticmethod(decode)
    encode = staticmethod(encode)


BUILTIN_CODECS = {'eom2': 'eo_tracking.measurement:Eom2Codec'}


def load_measurement_codec(spec: str) -> MeasurementCodec:
    target = BUILTIN_CODECS.get(spec, spec)
    if ':' not in target:
        raise ValueError(
            f"tracking.measurement_codec {spec!r} is neither a built-in nor module:ClassName")
    module_name, _, attribute = target.partition(':')
    try:
        codec = getattr(importlib.import_module(module_name), attribute)()
    except (ImportError, AttributeError, TypeError) as error:
        raise ValueError(f"cannot load tracking.measurement_codec {spec!r}: {error}") from error
    if not callable(getattr(codec, 'decode', None)) or not callable(getattr(codec, 'encode', None)):
        raise ValueError(
            f"tracking.measurement_codec {spec!r} must implement decode(data) and encode(measurement)")
    return codec
