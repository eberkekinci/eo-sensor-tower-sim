'Typed internal data structures for the acquisition layer.'

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Final

# Webots camera buffers are BGRA, 4 bytes per pixel: +0 B, +1 G, +2 R, +3 A.
# Verified in /usr/local/webots/lib/controller/python/controller/camera.py
# (`imageGetRed` reads offset +2, `imageGetBlue` reads offset +0).
PIXEL_FORMAT_BGRA8: Final = "BGRA8"
PIXEL_FORMAT_GRAY8: Final = "GRAY8"
BYTES_PER_BGRA_PIXEL: Final = 4


class Provenance(str, Enum):
    """How a sample came to exist."""

    NATIVE = "native"                # read directly from a Webots device update
    INTERPOLATED = "interpolated"    # derived between two native samples


@dataclass(frozen=True)
class SampleMeta:
    """Identity and timing metadata carried by every sample."""

    stream: str
    seq: int
    sim_time_s: float
    provenance: Provenance

    def __post_init__(self) -> None:
        if self.seq < 0:
            raise ValueError(f"{self.stream}: sequence number must not be negative ({self.seq}).")
        if not math.isfinite(self.sim_time_s) or self.sim_time_s < 0.0:
            raise ValueError(
                f"{self.stream}: sim_time_s must be a finite, non-negative simulation "
                f"timestamp ({self.sim_time_s})."
            )


@dataclass(frozen=True)
class _Frame:
    """Common image-frame fields. `data` is always an owned copy."""

    meta: SampleMeta
    width_px: int
    height_px: int
    data: bytes
    pixel_format: str

    def __post_init__(self) -> None:
        expected = self.width_px * self.height_px * self.bytes_per_pixel
        if len(self.data) != expected:
            raise ValueError(
                f"{self.meta.stream}: {self.pixel_format} frame is {len(self.data)} bytes, "
                f"expected {expected} for {self.width_px}x{self.height_px}."
            )

    @property
    def bytes_per_pixel(self) -> int:
        return BYTES_PER_BGRA_PIXEL if self.pixel_format == PIXEL_FORMAT_BGRA8 else 1


@dataclass(frozen=True)
class RgbFrame(_Frame):
    'Camera 1 colour frame, held in the native Webots BGRA byte order.'

    pixel_format: str = PIXEL_FORMAT_BGRA8


@dataclass(frozen=True)
class GrayscaleFrame(_Frame):
    """Camera 2/3 frame after application-level grayscale conversion (1 byte/px)."""

    pixel_format: str = PIXEL_FORMAT_GRAY8


@dataclass(frozen=True)
class ImuSample:
    """One full-IMU update: orientation, angular rate, and proper acceleration."""

    meta: SampleMeta
    roll_pitch_yaw_rad: tuple[float, float, float]
    angular_rate_rad_s: tuple[float, float, float]
    linear_acceleration_m_s2: tuple[float, float, float]


@dataclass(frozen=True)
class LrfSample:
    """One scalar laser-rangefinder update.

    `in_configured_range` is a device-level observation, not a target decision:
    it only says whether the raw metre reading falls inside the configured
    `lrf.range_m` envelope. Interpreting a saturated return is consumer work.
    """

    meta: SampleMeta
    range_m: float
    in_configured_range: bool


@dataclass(frozen=True)
class PanTiltState:
    """Measured pan/tilt joint angles from the two PositionSensors."""

    meta: SampleMeta
    pan_rad: float
    tilt_rad: float


@dataclass(frozen=True)
class InterpolatedPanTiltState:
    """Pan/tilt state derived between two native samples (never measured).

    Distinct from `PanTiltState` by type, by stream name, and by
    `meta.provenance`. It records the two native sequence numbers it was built
    from so a consumer can always recover the measured endpoints.
    """

    meta: SampleMeta
    pan_rad: float
    tilt_rad: float
    from_seq: int
    to_seq: int
    fraction: float                  # 0.0 at `from_seq`, 1.0 at `to_seq`
    source_interval_s: float

    def __post_init__(self) -> None:
        if self.meta.provenance is not Provenance.INTERPOLATED:
            raise ValueError("InterpolatedPanTiltState must carry Provenance.INTERPOLATED.")
        if not 0.0 <= self.fraction <= 1.0:
            raise ValueError(f"interpolation fraction must be within [0, 1] ({self.fraction}).")


@dataclass(frozen=True)
class RateSetpoint:
    'A raw pan/tilt rate setpoint for the low-level motor adapter.'

    sim_time_s: float
    pan_rate_rad_s: float
    tilt_rate_rad_s: float

    def __post_init__(self) -> None:
        for label, value in (("pan_rate_rad_s", self.pan_rate_rad_s),
                             ("tilt_rate_rad_s", self.tilt_rate_rad_s),
                             ("sim_time_s", self.sim_time_s)):
            if not math.isfinite(value):
                raise ValueError(f"RateSetpoint.{label} must be finite, got {value!r}.")


@dataclass(frozen=True)
class FovSelection:
    """A raw horizontal-FOV selection for one commandable camera."""

    sim_time_s: float
    camera_name: str
    fov_rad: float

    def __post_init__(self) -> None:
        if not math.isfinite(self.fov_rad) or self.fov_rad <= 0.0:
            raise ValueError(
                f"FovSelection.fov_rad must be a finite positive angle in radians, got {self.fov_rad!r}."
            )
