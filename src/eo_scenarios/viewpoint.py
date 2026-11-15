#!/usr/bin/env python3
'Compute a Webots `Viewpoint.orientation` from a look-at, and decode existing ones.'

from __future__ import annotations

import argparse
import math
from typing import Final, Sequence

Vector = tuple[float, float, float]

#: The Webots viewpoint basis, in the node's own local frame.
FORWARD_LOCAL: Final[Vector] = (1.0, 0.0, 0.0)
UP_LOCAL: Final[Vector] = (0.0, 0.0, 1.0)

#: Webots' default vertical field of view for a Viewpoint, in radians. Used only
#: to report what the frame will contain.
DEFAULT_FIELD_OF_VIEW_RAD: Final = 0.785398


def _normalise(v: Sequence[float]) -> Vector:
    norm = math.sqrt(sum(component * component for component in v))
    if norm == 0.0:
        raise ValueError("cannot normalise a zero-length vector.")
    return (v[0] / norm, v[1] / norm, v[2] / norm)


def _cross(a: Sequence[float], b: Sequence[float]) -> Vector:
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def rotation_matrix(axis: Sequence[float], angle_rad: float) -> list[list[float]]:
    """Rodrigues' rotation as a local-to-world matrix."""
    x, y, z = _normalise(axis)
    cosine, sine, span = math.cos(angle_rad), math.sin(angle_rad), 1.0 - math.cos(angle_rad)
    return [[span * x * x + cosine,     span * x * y - sine * z, span * x * z + sine * y],
            [span * x * y + sine * z,   span * y * y + cosine,   span * y * z - sine * x],
            [span * x * z - sine * y,   span * y * z + sine * x, span * z * z + cosine]]


def apply(matrix: list[list[float]], v: Sequence[float]) -> Vector:
    return tuple(sum(matrix[row][column] * v[column] for column in range(3))
                 for row in range(3))                                   # type: ignore[return-value]


def matrix_to_axis_angle(matrix: list[list[float]]) -> tuple[float, float, float, float]:
    """Convert a rotation matrix to the `axis-x axis-y axis-z angle` Webots wants.

    Uses the quaternion route rather than the direct trace formula: the direct
    one loses the axis entirely at 180 degrees, which is a perfectly ordinary
    viewpoint (looking along -X).
    """
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2][1] - matrix[1][2]) / scale
        y = (matrix[0][2] - matrix[2][0]) / scale
        z = (matrix[1][0] - matrix[0][1]) / scale
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
        w = (matrix[2][1] - matrix[1][2]) / scale
        x = 0.25 * scale
        y = (matrix[0][1] + matrix[1][0]) / scale
        z = (matrix[0][2] + matrix[2][0]) / scale
    elif matrix[1][1] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
        w = (matrix[0][2] - matrix[2][0]) / scale
        x = (matrix[0][1] + matrix[1][0]) / scale
        y = 0.25 * scale
        z = (matrix[1][2] + matrix[2][1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
        w = (matrix[1][0] - matrix[0][1]) / scale
        x = (matrix[0][2] + matrix[2][0]) / scale
        y = (matrix[1][2] + matrix[2][1]) / scale
        z = 0.25 * scale
    angle = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    sine = math.sqrt(max(0.0, 1.0 - w * w))
    if sine < 1e-12:                       # no rotation: any axis will do
        return (0.0, 0.0, 1.0, 0.0)
    return (x / sine, y / sine, z / sine, angle)


def look_at(position: Sequence[float], target: Sequence[float],
            world_up: Sequence[float] = (0.0, 0.0, 1.0)) -> tuple[float, float, float, float]:
    """Orientation that puts `target` at the centre of frame, horizon level.

    Builds the matrix from its columns, which are by definition the world-frame
    images of the local axes: column 0 is where local +X goes (forward), column 2
    is where local +Z goes (up). `world_up` only removes the roll ambiguity; it
    is orthogonalised against the view direction, so it need not be perpendicular.
    """
    forward = _normalise([target[i] - position[i] for i in range(3)])
    if abs(_dot(forward, _normalise(world_up))) > 1.0 - 1e-9:
        raise ValueError(
            "the view direction is parallel to world up, so the roll is undefined; "
            "pass a different world_up (for a straight-down view, try 1 0 0)."
        )
    left = _normalise(_cross(world_up, forward))
    up = _cross(forward, left)
    columns = (forward, left, up)
    matrix = [[columns[column][row] for column in range(3)] for row in range(3)]
    return matrix_to_axis_angle(matrix)


def describe(orientation: Sequence[float], position: Sequence[float],
             field_of_view_rad: float = DEFAULT_FIELD_OF_VIEW_RAD) -> list[str]:
    """Say in plain terms what a viewpoint will show. Roll is the tell."""
    matrix = rotation_matrix(orientation[:3], orientation[3])
    forward, up = apply(matrix, FORWARD_LOCAL), apply(matrix, UP_LOCAL)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -forward[2]))))

    world_up = (0.0, 0.0, 1.0)
    projected = [world_up[i] - forward[i] * _dot(world_up, forward) for i in range(3)]
    if math.sqrt(sum(c * c for c in projected)) < 1e-9:
        roll = float("nan")                       # straight up or down: roll is free
    else:
        projected = _normalise(projected)
        roll = math.degrees(math.acos(max(-1.0, min(1.0, _dot(up, projected)))))

    lines = [f"  forward        ({forward[0]:+.4f}, {forward[1]:+.4f}, {forward[2]:+.4f})",
             f"  up             ({up[0]:+.4f}, {up[1]:+.4f}, {up[2]:+.4f})",
             f"  pitch          {pitch:+.2f} deg below the horizon",
             f"  roll           {roll:.2f} deg off level"
             + ("   <-- the horizon is tipped" if roll > 1.0 else "")]

    half = field_of_view_rad / 2.0
    bottom_deg = pitch + math.degrees(half)
    if bottom_deg <= 0.0:
        lines.append("  ground         NOT IN FRAME: the bottom edge is above the horizon")
    elif position[2] > 0.0:
        lines.append(f"  nearest ground {position[2] / math.tan(math.radians(bottom_deg)):.1f} m "
                     f"ahead (bottom edge {bottom_deg:.1f} deg below horizontal)")
    if forward[2] < -1e-9 and position[2] > 0.0:
        scale = -position[2] / forward[2]
        centre = [position[i] + forward[i] * scale for i in range(3)]
        lines.append(f"  frame centre   hits ground at "
                     f"({centre[0]:.1f}, {centre[1]:.1f}, {centre[2]:.1f})")
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--position", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"))
    parser.add_argument("--target", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="look-at point; omit when using --decode")
    parser.add_argument("--decode", type=float, nargs=4, metavar=("AX", "AY", "AZ", "ANGLE"),
                        help="describe an existing orientation instead of computing one")
    parser.add_argument("--field-of-view", type=float, default=DEFAULT_FIELD_OF_VIEW_RAD,
                        help="vertical FOV in radians (Webots default 0.785398)")
    arguments = parser.parse_args()

    if arguments.decode is not None:
        print("Existing orientation:")
        for line in describe(arguments.decode, arguments.position, arguments.field_of_view):
            print(line)
        return 0
    if arguments.target is None:
        parser.error("pass --target to compute an orientation, or --decode to read one.")

    orientation = look_at(arguments.position, arguments.target)
    print("Viewpoint {")
    print(f"  orientation {orientation[0]:.10f} {orientation[1]:.10f} "
          f"{orientation[2]:.10f} {orientation[3]:.10f}")
    print(f"  position {arguments.position[0]:g} {arguments.position[1]:g} "
          f"{arguments.position[2]:g}")
    print("}")
    print("\nWhich gives:")
    for line in describe(orientation, arguments.position, arguments.field_of_view):
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
