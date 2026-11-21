"""Where the laser lands in a camera image, from the published frame tree only.

Nothing here knows the tower's mounts: they arrive on the sensor_geometry
stream, so a structural change in configuration moves the mark with no client
change. Conventions are those of docs/reference/frames-and-units.md: camera and
LRF boresight is local +X, image right is -Y, image down is -Z, and a 640x512
pinhole with horizontal FOV H has f = width / (2 tan(H/2)), cx = width/2,
cy = height/2.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping

from eo_network.protocol import SensorGeometryValues
from eo_runtime.geometry import (
    IDENTITY, Quaternion, Vector, compose, quaternion_conjugate, quaternion_from_axis_angle, rotate,
)


class FrameTree:
    """Poses of the published frames in their common root, at given joint angles."""

    def __init__(self, geometry: SensorGeometryValues) -> None:
        self.version = geometry.version
        self.frames = {frame.name: frame for frame in geometry.frames}

    def __contains__(self, name: str) -> bool:
        return name in self.frames

    def pose(self, name: str, joints: Mapping[str, float]) -> tuple[Vector, Quaternion]:
        frame = self.frames[name]
        rotation = frame.rotation_xyzw
        if frame.joint_axis is not None:
            # The joint angle of the same name turns the frame about its axis.
            rotation = compose(((0.0, 0.0, 0.0), rotation),
                               ((0.0, 0.0, 0.0), quaternion_from_axis_angle(
                                   frame.joint_axis, joints.get(name, 0.0))))[1]
        local = (frame.translation_m, rotation)
        if frame.parent not in self.frames:
            return local                      # parent is the tree's root (e.g. vehicle)
        return compose(self.pose(frame.parent, joints), local)


def laser_pixel(tree: FrameTree, camera: str, lrf: str, range_m: float | None,
                fov_rad: float, width: int, height: int,
                joints: Mapping[str, float]) -> tuple[float, float] | None:
    """Image position of the laser return, or of its direction when `range_m` is None.

    None when the point is not in front of the camera.
    """
    camera_t, camera_q = tree.pose(camera, joints)
    lrf_t, lrf_q = tree.pose(lrf, joints)
    inverse = quaternion_conjugate(camera_q)
    if range_m is None:
        # No return: the beam's direction at infinity, free of mount parallax.
        point = rotate(inverse, rotate(lrf_q, (1.0, 0.0, 0.0)))
    else:
        hit = rotate(lrf_q, (range_m, 0.0, 0.0))
        world = (lrf_t[0] + hit[0] - camera_t[0], lrf_t[1] + hit[1] - camera_t[1],
                 lrf_t[2] + hit[2] - camera_t[2])
        point = rotate(inverse, world)
    if point[0] <= 1e-9:
        return None
    focal = width / (2.0 * math.tan(fov_rad / 2.0))
    return (width / 2.0 - focal * point[1] / point[0], height / 2.0 - focal * point[2] / point[0])


@dataclass(frozen=True)
class LaserMark:
    u: float
    v: float
    state: str            # hit | no_return | stale
    range_m: float | None


__all__ = ["FrameTree", "LaserMark", "laser_pixel", "IDENTITY"]
