'Every world must open on a level horizon with the ground in frame.'

from __future__ import annotations

import math
import re
import sys
import unittest
from world_fixtures import BUILTIN_WORLD_NAMES
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_scenarios.viewpoint import (  # noqa: E402
    FORWARD_LOCAL,
    UP_LOCAL,
    apply,
    look_at,
    rotation_matrix,
)

VIEWPOINT = re.compile(
    r"Viewpoint\s*\{(?P<body>[^}]*)\}", re.MULTILINE)
FIELD = r"{name}\s+({number})\s+({number})\s+({number})(?:\s+({number}))?"
NUMBER = r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?"

#: Webots' default vertical field of view for a Viewpoint.
FIELD_OF_VIEW_RAD = 0.785398

#: A viewpoint deliberately looking straight down or straight up has no defined
#: roll, and none of the project's worlds do. Nothing is exempt today; the set
#: exists so an intentional exception has to be declared rather than slipped in.
ROLL_EXEMPT: set[str] = set()


def parse_viewpoint(text: str) -> tuple[tuple[float, ...], tuple[float, ...]] | None:
    match = VIEWPOINT.search(text)
    if match is None:
        return None
    body = match.group("body")
    orientation = re.search(FIELD.format(name="orientation", number=NUMBER), body)
    position = re.search(FIELD.format(name="position", number=NUMBER), body)
    if orientation is None or position is None:
        return None
    return (tuple(float(g) for g in orientation.groups() if g is not None),
            tuple(float(g) for g in position.groups()[:3]))


def geometry(orientation, position):
    matrix = rotation_matrix(orientation[:3], orientation[3])
    forward, up = apply(matrix, FORWARD_LOCAL), apply(matrix, UP_LOCAL)
    pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, -forward[2]))))
    world_up = (0.0, 0.0, 1.0)
    projected = [world_up[i] - forward[i] * sum(world_up[j] * forward[j] for j in range(3))
                 for i in range(3)]
    norm = math.sqrt(sum(c * c for c in projected))
    if norm < 1e-9:
        return forward, up, pitch_deg, float("nan")
    projected = [c / norm for c in projected]
    roll_deg = math.degrees(math.acos(
        max(-1.0, min(1.0, sum(up[i] * projected[i] for i in range(3))))))
    return forward, up, pitch_deg, roll_deg


def worlds() -> list[Path]:
    return [ROOT / "worlds" / name for name in BUILTIN_WORLD_NAMES]


class ViewpointTest(unittest.TestCase):
    def test_every_world_declares_a_viewpoint(self) -> None:
        for world in worlds():
            with self.subTest(world=world.name):
                self.assertIsNotNone(parse_viewpoint(world.read_text(encoding="utf-8")),
                                     f"{world.name} has no parseable Viewpoint")

    def test_every_horizon_is_level(self) -> None:
        """Roll is the tell for a viewpoint built on the wrong axis convention."""
        for world in worlds():
            if world.stem in ROLL_EXEMPT:
                continue
            orientation, position = parse_viewpoint(world.read_text(encoding="utf-8"))
            _, _, _, roll = geometry(orientation, position)
            with self.subTest(world=world.name):
                self.assertLess(roll, 5.0,
                                f"{world.name} opens with the horizon rolled {roll:.1f} deg. "
                                f"A Viewpoint looks along local +X with +Z up, not -Z/+Y; "
                                f"regenerate with scripts/compute_viewpoint.py.")

    def test_the_ground_is_in_frame(self) -> None:
        """A view that never looks below the horizon shows no ground at all."""
        for world in worlds():
            orientation, position = parse_viewpoint(world.read_text(encoding="utf-8"))
            if position[2] <= 0.0:
                continue                      # below or on the floor: nothing to check
            _, _, pitch, _ = geometry(orientation, position)
            bottom = pitch + math.degrees(FIELD_OF_VIEW_RAD / 2.0)
            with self.subTest(world=world.name):
                self.assertGreater(
                    bottom, 0.0,
                    f"{world.name} looks {-pitch:.1f} deg above the horizon from "
                    f"{position[2]:.1f} m up, so the bottom edge of the frame is still "
                    f"{-bottom:.1f} deg above the horizon and no ground is visible.")

    def test_the_orientation_axis_is_normalised(self) -> None:
        for world in worlds():
            orientation, _ = parse_viewpoint(world.read_text(encoding="utf-8"))
            norm = math.sqrt(sum(c * c for c in orientation[:3]))
            with self.subTest(world=world.name):
                self.assertAlmostEqual(norm, 1.0, places=6,
                                       msg=f"{world.name} orientation axis is not a unit vector")


class ConventionTest(unittest.TestCase):
    'Pin the convention itself against a viewpoint the owner has confirmed.'

    KNOWN_GOOD = (0.25011570391868265, 0.5117484141638073, -0.8219219520453813,
                  1.0729262046664012)
    KNOWN_GOOD_POSITION = (-1.2785622629581976, 1.7546881635492606, 1.8605831250220366)

    def test_the_confirmed_viewpoint_looks_at_the_vehicle(self) -> None:
        """Under +X/+Z it points at the rig; under -Z/+Y it would not."""
        forward, _, _, roll = geometry(self.KNOWN_GOOD, self.KNOWN_GOOD_POSITION)
        toward_vehicle = [0.0 - self.KNOWN_GOOD_POSITION[i] for i in range(3)]
        norm = math.sqrt(sum(c * c for c in toward_vehicle))
        toward_vehicle = [c / norm for c in toward_vehicle]
        offset = math.degrees(math.acos(max(-1.0, min(1.0, sum(
            forward[i] * toward_vehicle[i] for i in range(3))))))
        self.assertLess(offset, 25.0, "the confirmed viewpoint should look at the vehicle")
        self.assertLess(roll, 5.0, "the confirmed viewpoint should be level")

    def test_look_at_round_trips_the_confirmed_viewpoint(self) -> None:
        matrix = rotation_matrix(self.KNOWN_GOOD[:3], self.KNOWN_GOOD[3])
        forward = apply(matrix, FORWARD_LOCAL)
        target = [self.KNOWN_GOOD_POSITION[i] + forward[i] * 3.0 for i in range(3)]
        again = look_at(self.KNOWN_GOOD_POSITION, target)
        for expected, actual in zip(self.KNOWN_GOOD, again):
            self.assertAlmostEqual(expected, actual, places=4)

    def test_look_at_puts_the_target_dead_centre(self) -> None:
        position, target = (-16.0, -11.0, 7.0), (2.0, 1.0, 5.0)
        forward, _, _, roll = geometry(look_at(position, target), position)
        wanted = [target[i] - position[i] for i in range(3)]
        norm = math.sqrt(sum(c * c for c in wanted))
        wanted = [c / norm for c in wanted]
        for expected, actual in zip(wanted, forward):
            self.assertAlmostEqual(expected, actual, places=9)
        self.assertAlmostEqual(roll, 0.0, places=9)

    def test_look_at_refuses_an_undefined_roll(self) -> None:
        """Straight down has no natural up; failing loudly beats guessing one."""
        with self.assertRaises(ValueError):
            look_at((0.0, 0.0, 10.0), (0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
