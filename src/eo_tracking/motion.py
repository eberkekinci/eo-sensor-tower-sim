"""Camera bearing projection and bounded gyro rotation, using FLU camera axes.

Image right is -Y, image down is -Z, optical boresight is +X. Gyro rotation of
the camera changes a stationary ray by dr/dt = -omega cross r.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from typing import Sequence

@dataclass(frozen=True)
class GyroPoint:
    seq: int
    sim_time_ns: int
    angular_rate_rad_s: tuple[float, float, float]

def ray_from_angles(x: float, y: float) -> tuple[float, float, float]:
    return (1.0, -math.tan(x), -math.tan(y))

def angles_from_ray(ray: Sequence[float]) -> tuple[float, float]:
    if ray[0] <= 0:
        raise ValueError('predicted ray is behind the camera')
    return math.atan2(-ray[1], ray[0]), math.atan2(-ray[2], ray[0])

def cross(a, b) -> tuple[float, float, float]:
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])

def rotate(ray, rotation_vector) -> tuple[float, float, float]:
    angle = math.sqrt(sum(v*v for v in rotation_vector))
    if angle == 0:
        return tuple(ray)
    axis = tuple(v/angle for v in rotation_vector)
    perpendicular = cross(axis, ray)
    dot = sum(a*b for a, b in zip(axis, ray))
    c, s = math.cos(angle), math.sin(angle)
    return tuple(c*r + s*p + (1-c)*dot*a for r, p, a in zip(ray, perpendicular, axis))

def camera_rotation(ray, samples: Sequence[GyroPoint], start_ns: int,
                    end_ns: int, max_gap_s: float) -> tuple[float, float, float]:
    """Rotate a stationary scene ray through a fully covered gyro interval.

    Missing coverage is explicit, never extrapolated from a stale last gyro.
    Samples may be tracker GyroSample objects with the same three attributes.
    """
    if end_ns < start_ns:
        raise ValueError('gyro interval runs backwards')
    if start_ns == end_ns:
        return tuple(ray)
    baseline = next((i for i in range(len(samples)-1, -1, -1)
                     if samples[i].sim_time_ns <= start_ns), None)
    if baseline is None or not samples or samples[-1].sim_time_ns < end_ns:
        raise ValueError('gyro interval is not fully covered')
    result = tuple(ray)
    for previous, current in zip(samples[baseline:], samples[baseline+1:]):
        raw_dt = current.sim_time_ns - previous.sim_time_ns
        if raw_dt <= 0 or raw_dt > round(max_gap_s*1e9) or current.seq != previous.seq+1:
            raise ValueError('gyro interval has a sequence/timestamp gap')
        lo, hi = max(start_ns, previous.sim_time_ns), min(end_ns, current.sim_time_ns)
        if hi > lo:
            fraction = ((lo+hi)/2-previous.sim_time_ns) / raw_dt
            omega = tuple(a+(b-a)*fraction for a, b in zip(previous.angular_rate_rad_s, current.angular_rate_rad_s))
            if not all(math.isfinite(v) for v in omega):
                raise ValueError('nonfinite gyro sample')
            result = rotate(result, tuple(-v*(hi-lo)/1e9 for v in omega))
        if current.sim_time_ns >= end_ns:
            return result
    raise ValueError('gyro interval lacks its final sample')

def apparent_rates(ray, omega) -> tuple[float, float]:
    dx, dy, dz = (-v for v in cross(omega, ray))
    x, y, z = ray
    return ((y*dx-x*dy)/(x*x+y*y), (z*dx-x*dz)/(x*x+z*z))

def joint_jacobian(ray, tilt: float) -> tuple[tuple[float, float], tuple[float, float]]:
    pan = apparent_rates(ray, (-math.sin(tilt), 0., math.cos(tilt)))
    tilt_column = apparent_rates(ray, (0., 1., 0.))
    return ((pan[0], tilt_column[0]), (pan[1], tilt_column[1]))

def solve_rates(matrix, demand, minimum_determinant: float) -> tuple[float, float]:
    (a,b), (c,d) = matrix
    determinant = a*d-b*c
    if abs(determinant) < minimum_determinant:
        raise ValueError('camera/joint projection is near singular')
    return ((d*demand[0]-b*demand[1])/determinant,
            (a*demand[1]-c*demand[0])/determinant)
