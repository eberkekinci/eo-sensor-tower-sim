"""Application-level image conversion for Cameras 2 and 3.

**Channel order is BGRA, not RGBA.** Webots camera buffers are 4 bytes per
pixel laid out as +0 Blue, +1 Green, +2 Red, +3 Alpha. This is verified in
`/usr/local/webots/lib/controller/python/controller/camera.py`, where
`imageGetRed()` reads offset +2 and `imageGetBlue()` reads offset +0.

Reading the buffer as RGBA swaps red and blue. Because the luminance weights
differ so much (0.299 R vs 0.114 B) the result still *looks* like a plausible
grayscale image while being numerically wrong at every pixel, so the ordering is
asserted here and unit-tested with a synthetic known-colour buffer rather than
being checked by eye.

Buffer lifetime: the R2025a Python binding's `Camera.getImage()` materialises a
new immutable `bytes` object per call (`bytes(wb.wb_camera_get_image(...).contents)`),
so the value it returns is already an owned copy and stays valid across steps.
The underlying C buffer is only valid until the next `wb_robot_step`, so a raw
ctypes pointer must never be retained. Producers here consume the `bytes` copy.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Final

from .samples import BYTES_PER_BGRA_PIXEL

# ITU-R BT.601 luma weights in Q8 fixed point: (77 R + 150 G + 29 B) >> 8.
# Integer arithmetic keeps the conversion bit-exact and reproducible across the

LUMA_Q8_RED: Final = 77
LUMA_Q8_GREEN: Final = 150
LUMA_Q8_BLUE: Final = 29
LUMA_Q8_SHIFT: Final = 8

# Byte offsets inside one BGRA pixel. Never inline these numbers.
OFFSET_BLUE: Final = 0
OFFSET_GREEN: Final = 1
OFFSET_RED: Final = 2
OFFSET_ALPHA: Final = 3

try:  # numpy keeps the 640x512 conversion off the millisecond scale.
    import numpy as _np
except ImportError:  # pragma: no cover - exercised only on a numpy-less host
    _np = None

NUMPY_AVAILABLE: Final = _np is not None


class ImageFormatError(ValueError):
    """Raised when a buffer does not match the declared frame geometry."""


def _check_bgra(buffer: bytes, width_px: int, height_px: int) -> None:
    expected = width_px * height_px * BYTES_PER_BGRA_PIXEL
    if len(buffer) != expected:
        raise ImageFormatError(
            f"BGRA buffer is {len(buffer)} bytes, expected {expected} for "
            f"{width_px}x{height_px} at {BYTES_PER_BGRA_PIXEL} bytes/pixel."
        )


def bgra_to_gray8_python(buffer: bytes, width_px: int, height_px: int) -> bytes:
    """Reference conversion. Explicit per-offset indexing, no numpy."""
    _check_bgra(buffer, width_px, height_px)
    return bytes(
        (LUMA_Q8_RED * buffer[index + OFFSET_RED]
         + LUMA_Q8_GREEN * buffer[index + OFFSET_GREEN]
         + LUMA_Q8_BLUE * buffer[index + OFFSET_BLUE]) >> LUMA_Q8_SHIFT
        for index in range(0, len(buffer), BYTES_PER_BGRA_PIXEL)
    )


def bgra_to_gray8_numpy(buffer: bytes, width_px: int, height_px: int) -> bytes:
    """Vectorised conversion; bit-identical to the reference implementation."""
    if _np is None:  # pragma: no cover - guarded by NUMPY_AVAILABLE at call sites
        raise RuntimeError("numpy is not available; use bgra_to_gray8_python.")
    _check_bgra(buffer, width_px, height_px)
    pixels = _np.frombuffer(buffer, dtype=_np.uint8).reshape(-1, BYTES_PER_BGRA_PIXEL)
    # uint32 accumulation: the maximum weighted sum is 256 * 255 = 65280.
    luma = (LUMA_Q8_RED * pixels[:, OFFSET_RED].astype(_np.uint32)
            + LUMA_Q8_GREEN * pixels[:, OFFSET_GREEN].astype(_np.uint32)
            + LUMA_Q8_BLUE * pixels[:, OFFSET_BLUE].astype(_np.uint32)) >> LUMA_Q8_SHIFT
    return luma.astype(_np.uint8).tobytes()


def bgra_to_gray8(buffer: bytes, width_px: int, height_px: int) -> bytes:
    """Convert a Webots BGRA camera buffer to 8-bit grayscale."""
    if NUMPY_AVAILABLE:
        return bgra_to_gray8_numpy(buffer, width_px, height_px)
    return bgra_to_gray8_python(buffer, width_px, height_px)


def bgra_to_rgb24(buffer: bytes, width_px: int, height_px: int) -> bytes:
    """Repack BGRA to packed RGB24 (for PPM evidence and colour consumers)."""
    _check_bgra(buffer, width_px, height_px)
    if NUMPY_AVAILABLE:
        pixels = _np.frombuffer(buffer, dtype=_np.uint8).reshape(-1, BYTES_PER_BGRA_PIXEL)
        return pixels[:, [OFFSET_RED, OFFSET_GREEN, OFFSET_BLUE]].tobytes()
    rgb = bytearray(width_px * height_px * 3)
    for pixel in range(width_px * height_px):
        source = pixel * BYTES_PER_BGRA_PIXEL
        destination = pixel * 3
        rgb[destination] = buffer[source + OFFSET_RED]
        rgb[destination + 1] = buffer[source + OFFSET_GREEN]
        rgb[destination + 2] = buffer[source + OFFSET_BLUE]
    return bytes(rgb)


def mean_channel(buffer: bytes, width_px: int, height_px: int, offset: int,
                 left_px: int, top_px: int, right_px: int, bottom_px: int) -> float:
    """Mean value of one BGRA channel over a pixel rectangle.

    `offset` must be one of OFFSET_BLUE / OFFSET_GREEN / OFFSET_RED. This reads
    the *colour source*, so it can identify which part of the scene is red
    independently of the grayscale conversion under test.
    """
    _check_bgra(buffer, width_px, height_px)
    if offset not in (OFFSET_BLUE, OFFSET_GREEN, OFFSET_RED):
        raise ImageFormatError(f"offset must be a BGRA colour channel, got {offset}.")
    total = 0
    for row in range(top_px, bottom_px):
        base = row * width_px * BYTES_PER_BGRA_PIXEL
        for column in range(left_px, right_px):
            total += buffer[base + column * BYTES_PER_BGRA_PIXEL + offset]
    count = (right_px - left_px) * (bottom_px - top_px)
    if count <= 0:
        raise ImageFormatError(
            f"region ({left_px},{top_px})-({right_px},{bottom_px}) encloses no pixels.")
    return total / count


def mean_gray(gray: bytes, width_px: int, height_px: int,
              left_px: int, top_px: int, right_px: int, bottom_px: int) -> float:
    """Mean grayscale level over a pixel rectangle; [left, right) x [top, bottom).

    Used to turn the red-versus-blue channel-order check into a number that can
    be recorded alongside the human GUI observation.
    """
    if len(gray) != width_px * height_px:
        raise ImageFormatError(
            f"grayscale buffer is {len(gray)} bytes, expected {width_px * height_px}."
        )
    if not (0 <= left_px < right_px <= width_px and 0 <= top_px < bottom_px <= height_px):
        raise ImageFormatError(
            f"region ({left_px},{top_px})-({right_px},{bottom_px}) is not inside "
            f"a {width_px}x{height_px} image."
        )
    total = 0
    for row in range(top_px, bottom_px):
        start = row * width_px
        total += sum(gray[start + left_px:start + right_px])
    count = (right_px - left_px) * (bottom_px - top_px)
    return total / count


def write_ppm(path: Path, buffer: bytes, width_px: int, height_px: int) -> None:
    """Write a BGRA buffer as a binary P6 PPM (colour evidence image)."""
    rgb = bgra_to_rgb24(buffer, width_px, height_px)
    path.write_bytes(f"P6\n{width_px} {height_px}\n255\n".encode("ascii") + rgb)


def write_pgm(path: Path, gray: bytes, width_px: int, height_px: int) -> None:
    """Write an 8-bit grayscale buffer as a binary P5 PGM (evidence image)."""
    if len(gray) != width_px * height_px:
        raise ImageFormatError(
            f"grayscale buffer is {len(gray)} bytes, expected {width_px * height_px}."
        )
    path.write_bytes(f"P5\n{width_px} {height_px}\n255\n".encode("ascii") + gray)


def expected_gray(red: int, green: int, blue: int) -> int:
    """The correct grayscale level for one colour; used by tests and docs."""
    return (LUMA_Q8_RED * red + LUMA_Q8_GREEN * green + LUMA_Q8_BLUE * blue) >> LUMA_Q8_SHIFT
