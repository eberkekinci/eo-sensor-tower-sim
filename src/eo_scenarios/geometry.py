"""Rotation helpers for scenario validation."""
from __future__ import annotations
import math
from typing import Sequence

def mat_vec(matrix: Sequence[float], vector: Sequence[float]) -> tuple[float, float, float]:
    if len(matrix) != 9 or len(vector) != 3:
        raise ValueError("orientation must contain 9 values and vector 3 values")
    return tuple(sum(float(matrix[3 * row + column]) * float(vector[column]) for column in range(3))
                 for row in range(3))

def axis_angle_matrix(rotation: Sequence[float]) -> tuple[float, ...]:
    if len(rotation) != 4:
        raise ValueError("axis-angle rotation must contain 4 values")
    x, y, z, angle = (float(value) for value in rotation)
    magnitude = math.sqrt(x*x + y*y + z*z)
    if magnitude == 0.0:
        if angle == 0.0:
            return (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        raise ValueError("nonzero angle requires a nonzero axis")
    x, y, z = x / magnitude, y / magnitude, z / magnitude
    c, s, q = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return (c+x*x*q, x*y*q-z*s, x*z*q+y*s,
            y*x*q+z*s, c+y*y*q, y*z*q-x*s,
            z*x*q-y*s, z*y*q+x*s, c+z*z*q)
