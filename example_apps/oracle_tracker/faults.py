"""Tracker faults the oracle can inject, one `--fault name=value` each.

Every fault reproduces a mistake a real tracker makes, and the tracking analyser
must name it (docs/reference/tracking-debug.md#oracle-tracker). The maths follows
the analyser's synthetic runs (tests/synthetic_tracking_run.py): pixel offsets
are `f * tan(bearing)` from the image centre, with `f` the true focal length; the
tracker converts them back with its own (possibly wrong) focal lengths.

| Fault | Effect | Expected finding |
|---|---|---|
| fov_deg=V, fov_scale=K | converts pixels with FOV V (or K x the actual FOV) | tracker.fov_scale |
| vertical_uses_height=1 | vertical focal length from the image height | tracker.axis_scale_mismatch |
| bias_px=X,Y | constant pixel offset | tracker.bias |
| noise_px=S | Gaussian pixel noise, S px per axis | tracker.noise |
| flip=x, flip=y | sign flip of that axis | tracker.sign_flip |
| capture_shift_ms=D | claims a capture time D ms off the frame's | tracker.capture_time_mismatch |
| extra_latency_ms=D | sends D ms later, honest stamps | tracker.latency_high |
| drop_fraction=P | drops each measurement with probability P | none (input coverage 1-P) |
| ff_units=rad, ff_units=px | feedforward in rad/s or px/s instead of deg/s | tracker.ff_units |
| ff_scale=K | feedforward times K | tracker.ff_scale |
| ff_sign=-1 | feedforward sign flipped | tracker.ff_sign |
| ff_camera_rotation=K | K x the camera's apparent rotation left in the feedforward | tracker.ff_camera_rotation |
| switch_target_at_s=T,ID | follows target ID from simulation time T | tracker.target_switch |
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, fields
from typing import Sequence

import numpy as np

#: Fault name -> the finding the analyser must rank first in the tracker link
#: (None: no tracker finding; the matrix checks input coverage instead).
EXPECTED_FINDING = {
    "fov_deg": "tracker.fov_scale", "fov_scale": "tracker.fov_scale",
    "vertical_uses_height": "tracker.axis_scale_mismatch", "bias_px": "tracker.bias",
    "noise_px": "tracker.noise", "flip": "tracker.sign_flip",
    "capture_shift_ms": "tracker.capture_time_mismatch", "extra_latency_ms": "tracker.latency_high",
    "drop_fraction": None, "ff_units": "tracker.ff_units", "ff_scale": "tracker.ff_scale",
    "ff_sign": "tracker.ff_sign", "ff_camera_rotation": "tracker.ff_camera_rotation",
    "switch_target_at_s": "tracker.target_switch",
}
FAULT_NAMES = tuple(EXPECTED_FINDING)


class FaultError(ValueError):
    """A --fault argument that is not a known fault with a valid value."""


@dataclass(frozen=True)
class Faults:
    fov_deg: float | None = None
    fov_scale: float | None = None
    vertical_uses_height: bool = False
    bias_px: tuple[float, float] = (0.0, 0.0)
    noise_px: float = 0.0
    flip: tuple[bool, bool] = (False, False)
    capture_shift_ms: float = 0.0
    extra_latency_ms: float = 0.0
    drop_fraction: float = 0.0
    ff_units: str = "deg"
    ff_scale: float = 1.0
    ff_sign: float = 1.0
    ff_camera_rotation: float = 0.0
    switch_target_at_s: tuple[float, str] | None = None
    given: tuple[str, ...] = field(default=(), compare=False)

    @property
    def names(self) -> tuple[str, ...]:
        return self.given

    def describe(self) -> dict[str, object]:
        return {name: getattr(self, name) for name in self.given}


def _number(name: str, text: str, *, low: float | None = None, high: float | None = None,
            positive: bool = False) -> float:
    try:
        value = float(text)
    except ValueError:
        raise FaultError(f"--fault {name}={text}: not a number") from None
    if not math.isfinite(value) or (positive and value <= 0) or (low is not None and value < low) \
            or (high is not None and value > high):
        bounds = "positive" if positive else f"in [{low}, {high}]"
        raise FaultError(f"--fault {name}={text}: must be finite and {bounds}")
    return value


def parse_faults(specs: Sequence[str]) -> Faults:
    """Faults from `name=value` strings (repeatable; each name at most once)."""
    values: dict[str, object] = {}
    for spec in specs:
        name, sep, text = spec.partition("=")
        name, text = name.strip(), text.strip()
        if not sep or not text:
            raise FaultError(f"--fault {spec!r}: expected name=value")
        if name not in FAULT_NAMES:
            raise FaultError(f"--fault {name}: unknown fault; known: {', '.join(FAULT_NAMES)}")
        if name in values:
            raise FaultError(f"--fault {name} given twice")
        if name == "fov_deg":
            values[name] = _number(name, text, low=1.0, high=170.0)
        elif name == "fov_scale":
            values[name] = _number(name, text, positive=True, high=5.0)
        elif name == "vertical_uses_height":
            if text not in ("0", "1"):
                raise FaultError(f"--fault {name}={text}: must be 0 or 1")
            values[name] = text == "1"
        elif name == "bias_px":
            parts = text.split(",")
            if len(parts) != 2:
                raise FaultError(f"--fault bias_px={text}: expected X,Y")
            values[name] = tuple(_number(name, p, low=-1000.0, high=1000.0) for p in parts)
        elif name == "noise_px":
            values[name] = _number(name, text, low=0.0, high=100.0)
        elif name == "flip":
            axes = {a.strip() for a in text.split(",")}
            if not axes or not axes <= {"x", "y"}:
                raise FaultError(f"--fault flip={text}: expected x, y or x,y")
            values[name] = ("x" in axes, "y" in axes)
        elif name in ("capture_shift_ms",):
            values[name] = _number(name, text, low=-1000.0, high=1000.0)
        elif name == "extra_latency_ms":
            values[name] = _number(name, text, low=0.0, high=1000.0)
        elif name == "drop_fraction":
            values[name] = _number(name, text, low=0.0, high=1.0)
        elif name == "ff_units":
            if text not in ("deg", "rad", "px"):
                raise FaultError(f"--fault ff_units={text}: expected rad or px (deg is correct)")
            values[name] = text
        elif name == "ff_scale":
            values[name] = _number(name, text, low=-100.0, high=100.0)
        elif name == "ff_sign":
            if text not in ("-1", "1"):
                raise FaultError(f"--fault ff_sign={text}: expected -1")
            values[name] = float(text)
        elif name == "ff_camera_rotation":
            values[name] = _number(name, text, low=-10.0, high=10.0)
        elif name == "switch_target_at_s":
            time_text, sep, target_id = text.partition(",")
            if not sep or not target_id.strip():
                raise FaultError(f"--fault switch_target_at_s={text}: expected T,ID")
            values[name] = (_number(name, time_text, low=0.0), target_id.strip())
    if "fov_deg" in values and "fov_scale" in values:
        raise FaultError("--fault fov_deg and fov_scale both set the tracker's FOV; give one")
    known = {f.name for f in fields(Faults)}
    return Faults(**{k: v for k, v in values.items() if k in known}, given=tuple(values))


# ---------------------------------------------------------------- the fault maths
def focal_px(width_px: float, fov_rad: float) -> float:
    return width_px / (2.0 * math.tan(fov_rad / 2.0))


def tracker_focals(faults: Faults, width_px: int, height_px: int, fov_rad: float) -> tuple[float, float]:
    """The focal lengths (px) the faulty tracker converts pixels with, per axis."""
    if faults.fov_deg is not None:
        used = math.radians(faults.fov_deg)
    elif faults.fov_scale is not None:
        used = min(faults.fov_scale * fov_rad, math.radians(179.0))
    else:
        used = fov_rad
    fx = focal_px(width_px, used)
    fy = focal_px(height_px, used) if faults.vertical_uses_height else fx
    return fx, fy


def reported_bearing(faults: Faults, ax_rad: float, ay_rad: float, width_px: int, height_px: int,
                     fov_rad: float, noise: tuple[float, float] = (0.0, 0.0)) -> tuple[float, float]:
    """(x, y) degrees the tracker reports for a target at true bearing (ax, ay).

    `noise` is a standard-normal pair; it is scaled by `noise_px`.
    """
    f_true = focal_px(width_px, fov_rad)
    fx, fy = tracker_focals(faults, width_px, height_px, fov_rad)
    u = f_true * math.tan(ax_rad) + faults.bias_px[0] + faults.noise_px * noise[0]
    v = f_true * math.tan(ay_rad) + faults.bias_px[1] + faults.noise_px * noise[1]
    x, y = math.degrees(math.atan(u / fx)), math.degrees(math.atan(v / fy))
    return (-x if faults.flip[0] else x, -y if faults.flip[1] else y)


def reported_feedforward(faults: Faults, los_deg_s: tuple[float, float], rotation_deg_s: tuple[float, float],
                         width_px: int, fov_rad: float) -> tuple[float, float]:
    """The feedforward the tracker reports from the true LOS rate (camera rotation removed)
    and the camera's apparent rotation rate at the target, both deg/s."""
    ff = np.array(los_deg_s, float) + faults.ff_camera_rotation * np.array(rotation_deg_s, float)
    if faults.ff_units == "rad":
        ff = np.radians(ff)
    elif faults.ff_units == "px":
        ff = np.radians(ff) * focal_px(width_px, fov_rad)
    ff = ff * faults.ff_scale * faults.ff_sign
    return float(ff[0]), float(ff[1])


def target_at(faults: Faults, default: str, capture_s: float) -> str:
    """The target the tracker follows at `capture_s` (simulation seconds)."""
    switch = faults.switch_target_at_s
    return switch[1] if switch is not None and capture_s >= switch[0] else default
