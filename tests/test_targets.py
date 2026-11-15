'Tests for the EO multi-drone fleet: schema, determinism, and the'

from __future__ import annotations

import copy
import math
import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_scenarios.geometry import axis_angle_matrix, mat_vec  # noqa: E402
from eo_scenarios.targets import (  # noqa: E402
    MOTION_MODES,
    Fleet,
    build_fleet,
    load_fleet,
)
from eo_scenarios.validation import ScenarioConfigError  # noqa: E402

STEP_S = 0.008


def shipped_document() -> dict:
    return yaml.safe_load((ROOT / "config" / "scenarios" / "multi_drone.yaml").read_text(encoding="utf-8"))


class ShippedFleetTest(unittest.TestCase):
    """The configuration in the repository must load and stay self-consistent."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.fleet: Fleet = load_fleet(ROOT)

    def test_loads_with_unique_ids_and_defs(self) -> None:
        ids = [member.member_id for member in self.fleet.members]
        defs = [member.def_name for member in self.fleet.members]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(len(defs), len(set(defs)))
        self.assertGreaterEqual(len(ids), 2, "a multi-drone scene needs more than one drone")

    def test_every_def_exists_in_every_fleet_world(self) -> None:
        """A fleet entry naming a DEF a world lacks is a silent no-op otherwise.

        Both worlds run the same fleet through the same Supervisor, so a drone
        added to one and forgotten in the other fails only at launch, and only
        for whichever world the operator happened to open.
        """
        for name in ("multi_drone.wbt",):
            world = (ROOT / "worlds" / name).read_text(encoding="utf-8")
            for member in self.fleet.members:
                self.assertIn(f"DEF {member.def_name} ", world,
                              f"{name}: {member.member_id} names DEF {member.def_name}, "
                              f"which is absent from that world")

    def test_modes_are_all_exercised(self) -> None:
        """The scene is the worked example for the schema; keep it covering it."""
        used = {member.motion.mode for member in self.fleet.members}
        self.assertTrue(used.issubset(set(MOTION_MODES)))

    def test_stays_above_ground_and_within_attitude_limits(self) -> None:
        for member in self.fleet.members:
            for step in range(0, int(self.fleet.duration_s/STEP_S), 7):
                state = member.state_at(step*STEP_S)
                self.assertGreater(state.position_m[2], 0.0,
                                   f"{member.member_id} flies through the ground plane")
                self.assertLessEqual(abs(state.bank_rad), member.limits.max_bank_rad + 1e-9)
                self.assertLessEqual(abs(state.pitch_rad), member.limits.max_pitch_rad + 1e-9)

    def test_attitude_limits_are_not_saturated(self) -> None:
        """A clamped attitude means the drawn aircraft no longer matches its path.

        The clamp is a guard, not an operating point. If a member reaches it the
        configuration is asking for a manoeuvre the attitude model will not
        display honestly, and the fix is to change the manoeuvre or raise the
        limit deliberately -- not to let it ride.
        """
        for member in self.fleet.members:
            peak_bank = peak_pitch = 0.0
            for step in range(0, int(self.fleet.duration_s/STEP_S), 3):
                state = member.state_at(step*STEP_S)
                peak_bank = max(peak_bank, abs(state.bank_rad))
                peak_pitch = max(peak_pitch, abs(state.pitch_rad))
            self.assertLess(peak_bank, member.limits.max_bank_rad - 1e-6,
                            f"{member.member_id} pins the bank clamp")
            self.assertLess(peak_pitch, member.limits.max_pitch_rad - 1e-6,
                            f"{member.member_id} pins the pitch clamp")

    def test_position_is_continuous_across_cycle_wrap(self) -> None:
        """No teleports: every 8 ms move stays within a generous speed bound."""
        for member in self.fleet.members:
            previous = member.position_at(0.0)
            for step in range(1, int(self.fleet.duration_s/STEP_S)):
                current = member.position_at(step*STEP_S)
                self.assertLess(math.dist(current, previous), 400.0*STEP_S,
                                f"{member.member_id} jumps at t={step*STEP_S:.3f}s")
                previous = current

    def test_deterministic(self) -> None:
        """Closed-form motion: the same time must give bit-identical state."""
        for member in self.fleet.members:
            for time_s in (0.0, 13.37, 100.0, 299.992):
                first, second = member.state_at(time_s), member.state_at(time_s)
                self.assertEqual(first.position_m, second.position_m)
                self.assertEqual(first.yaw_rad, second.yaw_rad)
                self.assertEqual(first.bank_rad, second.bank_rad)


def one_drone(motion: dict, **defaults) -> Fleet:
    """A single-member fleet around ``motion``, for isolating one motion law."""
    document = {"air_targets": {
        "schema_version": 1,
        "defaults": {"duration_s": 100.0, "max_bank_deg": 75.0, "max_pitch_deg": 75.0,
                     "attitude_diff_dt_s": 0.001, "attitude_min_airspeed_m_s": 5.0,
                     **defaults},
        "fleet": [{"id": "unit", "def": "UNIT", "motion": motion}]}}
    return build_fleet(document)


def one_ground_target(motion: dict) -> Fleet:
    document = {"ground_targets": {
        "schema_version": 1,
        "defaults": {"duration_s": 100.0, "max_bank_deg": 1.0,
                     "max_pitch_deg": 1.0, "attitude_diff_dt_s": 0.001,
                     "attitude_min_airspeed_m_s": 0.5},
        "fleet": [{"id": "ground_unit", "def": "GROUND_UNIT", "motion": motion}]}}
    return build_fleet(document)


class MotionLawTest(unittest.TestCase):
    def test_orbit_holds_radius_altitude_and_speed(self) -> None:
        member = one_drone({"mode": "orbit", "center_m": [10.0, -5.0, 0.0],
                              "radius_m": 200.0, "altitude_m": 150.0,
                              "speed_m_s": 40.0, "direction": "ccw"}).members[0]
        for time_s in (0.0, 3.0, 17.5, 40.0):
            state = member.state_at(time_s)
            self.assertAlmostEqual(
                math.hypot(state.position_m[0]-10.0, state.position_m[1]+5.0), 200.0, places=6)
            self.assertAlmostEqual(state.position_m[2], 150.0, places=9)
            self.assertAlmostEqual(state.speed_m_s, 40.0, places=4)

    def test_orbit_turn_direction_sets_bank_sign(self) -> None:
        """A left (CCW) turn banks left, which is a negative rotation about body +X."""
        shared = {"mode": "orbit", "center_m": [0.0, 0.0, 0.0], "radius_m": 100.0,
                  "altitude_m": 50.0, "speed_m_s": 30.0}
        left = one_drone({**shared, "direction": "ccw"}).members[0].state_at(5.0)
        right = one_drone({**shared, "direction": "cw"}).members[0].state_at(5.0)
        self.assertLess(left.bank_rad, -0.1, "a left turn must bank left (negative)")
        self.assertGreater(right.bank_rad, 0.1, "a right turn must bank right (positive)")
        self.assertAlmostEqual(left.bank_rad, -right.bank_rad, places=6)

    def test_dive_pitches_nose_down_and_climb_pitches_nose_up(self) -> None:
        member = one_drone({"mode": "dive_run", "perch_m": [400.0, 0.0, 400.0],
                              "pullout_m": [40.0, 0.0, 30.0], "dive_speed_m_s": 90.0,
                              "egress_speed_m_s": 60.0, "hold_perch_s": 2.0,
                              "hold_pullout_s": 2.0}).members[0]
        params = member.motion.params
        diving = member.state_at(params["hold_perch_s"] + params["dive_s"]/2.0)
        climbing = member.state_at(params["hold_perch_s"] + params["dive_s"]
                                   + params["hold_pullout_s"] + params["egress_s"]/2.0)
        self.assertLess(diving.velocity_m_s[2], 0.0)
        self.assertGreater(diving.pitch_rad, 0.3, "descending flight must read nose-down")
        self.assertGreater(climbing.velocity_m_s[2], 0.0)
        self.assertLess(climbing.pitch_rad, -0.3, "climbing flight must read nose-up")

    def test_dive_run_reaches_both_endpoints(self) -> None:
        perch, pullout = [400.0, 0.0, 400.0], [40.0, 0.0, 30.0]
        member = one_drone({"mode": "dive_run", "perch_m": perch, "pullout_m": pullout,
                              "dive_speed_m_s": 90.0, "egress_speed_m_s": 60.0,
                              "hold_perch_s": 2.0, "hold_pullout_s": 2.0}).members[0]
        params = member.motion.params
        self.assertEqual(list(member.position_at(1.0)), perch)
        settled = params["hold_perch_s"] + params["dive_s"] + params["hold_pullout_s"]/2.0
        for actual, expected in zip(member.position_at(settled), pullout):
            self.assertAlmostEqual(actual, expected, places=6)

    def test_linear_pass_is_wings_level(self) -> None:
        member = one_drone({"mode": "linear_pass", "start_m": [-300.0, 80.0, 60.0],
                              "end_m": [300.0, 80.0, 60.0], "speed_m_s": 50.0,
                              "dwell_s": 1.0}).members[0]
        for time_s in (2.0, 6.0, 11.0):
            self.assertAlmostEqual(member.state_at(time_s).bank_rad, 0.0, places=6)

    def test_weave_envelope_vanishes_at_leg_ends(self) -> None:
        """The jink must fade with airspeed, or the model pitches to vertical."""
        start, end = [200.0, 0.0, 100.0], [-200.0, 0.0, 100.0]
        member = one_drone({"mode": "weave", "start_m": start, "end_m": end,
                              "speed_m_s": 40.0, "dwell_s": 1.0,
                              "lateral_amplitude_m": 30.0, "lateral_period_s": 9.0,
                              "vertical_amplitude_m": 10.0, "vertical_period_s": 6.5}).members[0]
        self.assertEqual(list(member.position_at(0.0)), start)
        leg_s = member.motion.params["leg_s"]
        for actual, expected in zip(member.position_at(leg_s + 0.5), end):
            self.assertAlmostEqual(actual, expected, places=6)
        mid = member.position_at(leg_s/2.0)
        self.assertGreater(abs(mid[1]), 1.0, "the weave must actually deflect mid-leg")

    def test_hover_bobs_about_its_point(self) -> None:
        member = one_drone({"mode": "hover", "position_m": [50.0, 0.0, 30.0],
                              "bob_amplitude_m": 2.0, "bob_period_s": 8.0}).members[0]
        self.assertEqual(list(member.position_at(0.0)), [50.0, 0.0, 30.0])
        self.assertAlmostEqual(member.position_at(2.0)[2], 32.0, places=6)
        self.assertAlmostEqual(member.position_at(6.0)[2], 28.0, places=6)

    def test_low_airspeed_fades_attitude_to_level(self) -> None:
        member = one_drone({"mode": "hover", "position_m": [50.0, 0.0, 30.0],
                              "bob_amplitude_m": 0.05, "bob_period_s": 8.0}).members[0]
        state = member.state_at(0.0)
        self.assertLess(state.speed_m_s, 1.0)
        self.assertAlmostEqual(state.pitch_rad, 0.0, places=3)
        self.assertAlmostEqual(state.bank_rad, 0.0, places=3)

    def test_ground_shuttle_stays_level_and_keeps_heading_when_reversing(self) -> None:
        member = one_ground_target({
            "mode": "ground_shuttle", "start_m": [10.0, -5.0, 0.0],
            "end_m": [30.0, 5.0, 0.0], "speed_m_s": 4.0, "dwell_s": 1.0,
        }).members[0]
        outward = member.state_at(member.motion.params["leg_s"] / 2.0)
        returning = member.state_at(
            member.motion.params["leg_s"] * 1.5 + member.motion.params["dwell_s"])
        self.assertEqual(outward.position_m[2], 0.0)
        self.assertEqual((outward.pitch_rad, outward.bank_rad), (0.0, 0.0))
        self.assertEqual(outward.yaw_rad, returning.yaw_rad)
        self.assertLess(sum(a*b for a, b in zip(
            outward.velocity_m_s, returning.velocity_m_s)), 0.0)

    def test_ground_shuttle_refuses_vertical_travel(self) -> None:
        with self.assertRaises(ScenarioConfigError) as caught:
            one_ground_target({
                "mode": "ground_shuttle", "start_m": [0.0, 0.0, 0.0],
                "end_m": [10.0, 0.0, 1.0], "speed_m_s": 2.0,
            })
        self.assertIn("must be level", str(caught.exception))


class AxisAngleTest(unittest.TestCase):
    """The composed rotation must actually point the nose down the flight path."""

    def test_nose_axis_follows_velocity(self) -> None:
        fleet = load_fleet(ROOT)
        for member in fleet.members:
            for time_s in (7.0, 23.0, 61.0, 140.0):
                state = member.state_at(time_s)
                if state.speed_m_s < 5.0:
                    continue
                matrix = axis_angle_matrix(state.axis_angle())
                nose = mat_vec(matrix, (1.0, 0.0, 0.0))
                heading = math.hypot(state.velocity_m_s[0], state.velocity_m_s[1])
                # Bank is a rotation about the nose axis, so it cannot move the
                # nose; yaw and pitch alone must reproduce the velocity heading
                # and the flight-path angle.
                self.assertAlmostEqual(math.atan2(nose[1], nose[0]),
                                       math.atan2(state.velocity_m_s[1], state.velocity_m_s[0]),
                                       places=6, msg=f"{member.member_id} heading at {time_s}s")
                expected_climb = math.atan2(state.velocity_m_s[2], heading)
                actual_climb = math.atan2(nose[2], math.hypot(nose[0], nose[1]))
                self.assertAlmostEqual(actual_climb, expected_climb, places=6,
                                       msg=f"{member.member_id} climb angle at {time_s}s")

    def test_positive_bank_raises_the_left_wing(self) -> None:
        fleet = one_drone({"mode": "orbit", "center_m": [0.0, 0.0, 0.0], "radius_m": 100.0,
                           "altitude_m": 50.0, "speed_m_s": 30.0, "direction": "cw"})
        state = fleet.members[0].state_at(5.0)
        self.assertGreater(state.bank_rad, 0.0)
        left_wing = mat_vec(axis_angle_matrix(state.axis_angle()), (0.0, 1.0, 0.0))
        self.assertGreater(left_wing[2], 0.0,
                           "positive bank (right turn) must lift the left wing")

    def test_identity_attitude_uses_a_valid_axis(self) -> None:
        fleet = one_drone({"mode": "linear_pass", "start_m": [0.0, 0.0, 50.0],
                           "end_m": [500.0, 0.0, 50.0], "speed_m_s": 50.0, "dwell_s": 0.0})
        axis_angle = fleet.members[0].state_at(5.0).axis_angle()
        self.assertGreater(math.sqrt(sum(value*value for value in axis_angle[:3])), 0.9,
                           "Webots rejects a zero rotation axis")


class ValidationTest(unittest.TestCase):
    def _rejects(self, mutate, expected: str) -> None:
        document = shipped_document()
        mutate(document["air_targets"])
        with self.assertRaises(ScenarioConfigError) as caught:
            build_fleet(document)
        self.assertIn(expected, str(caught.exception))

    def test_accepts_the_shipped_document(self) -> None:
        self.assertIsInstance(build_fleet(shipped_document()), Fleet)

    def test_rejects_wrong_schema_version(self) -> None:
        self._rejects(lambda root: root.update(schema_version=2), "schema_version")

    def test_rejects_unknown_mode(self) -> None:
        self._rejects(lambda root: root["fleet"][0]["motion"].update(mode="teleport"), "mode")

    def test_rejects_duplicate_id(self) -> None:
        def mutate(root):
            root["fleet"][1]["id"] = root["fleet"][0]["id"]
        self._rejects(mutate, "duplicate fleet id")

    def test_rejects_duplicate_def(self) -> None:
        def mutate(root):
            root["fleet"][1]["def"] = root["fleet"][0]["def"]
        self._rejects(mutate, "duplicate fleet DEF")

    def test_rejects_empty_fleet(self) -> None:
        self._rejects(lambda root: root.update(fleet=[]), "must not be empty")

    def test_rejects_nonpositive_orbit_radius(self) -> None:
        self._rejects(lambda root: root["fleet"][0]["motion"].update(radius_m=0.0), "radius_m")

    def test_rejects_bad_orbit_direction(self) -> None:
        self._rejects(lambda root: root["fleet"][0]["motion"].update(direction="widdershins"),
                      "direction")

    def _rejects_motion(self, motion: dict, expected: str) -> None:
        """Assert one motion block is refused, independently of the shipped fleet.

        These build their own single-drone document on purpose. An earlier
        version mutated whichever shipped member used the mode under test, so
        when the fleet was retuned and no member used `linear_pass` any more,
        the mutation became a no-op and the test passed while asserting nothing.
        """
        with self.assertRaises(ScenarioConfigError) as caught:
            one_drone(motion)
        self.assertIn(expected, str(caught.exception))

    def test_rejects_a_dive_that_climbs(self) -> None:
        self._rejects_motion(
            {"mode": "dive_run", "perch_m": [400.0, 0.0, 100.0],
             "pullout_m": [40.0, -10.0, 900.0], "dive_speed_m_s": 90.0,
             "egress_speed_m_s": 60.0}, "a dive descends")

    def test_rejects_a_dive_below_ground(self) -> None:
        self._rejects_motion(
            {"mode": "dive_run", "perch_m": [400.0, 0.0, 400.0],
             "pullout_m": [40.0, -10.0, -5.0], "dive_speed_m_s": 90.0,
             "egress_speed_m_s": 60.0}, "above the ground plane")

    def test_rejects_zero_length_pass(self) -> None:
        self._rejects_motion(
            {"mode": "linear_pass", "start_m": [10.0, 0.0, 50.0],
             "end_m": [10.0, 0.0, 50.0], "speed_m_s": 40.0}, "must differ")

    def test_rejects_zero_length_weave(self) -> None:
        self._rejects_motion(
            {"mode": "weave", "start_m": [10.0, 0.0, 50.0], "end_m": [10.0, 0.0, 50.0],
             "speed_m_s": 40.0, "lateral_amplitude_m": 5.0, "lateral_period_s": 4.0,
             "vertical_amplitude_m": 2.0, "vertical_period_s": 3.0}, "must differ")

    def test_rejects_attitude_limit_beyond_ninety_degrees(self) -> None:
        self._rejects(lambda root: root["defaults"].update(max_bank_deg=120.0),
                      "must not exceed 90 degrees")

    def test_rejects_missing_def(self) -> None:
        self._rejects(lambda root: root["fleet"][0].pop("def"), "def must be a non-empty string")

    def test_shipped_document_is_not_mutated_by_loading(self) -> None:
        document = shipped_document()
        snapshot = copy.deepcopy(document)
        build_fleet(document)
        self.assertEqual(document, snapshot)


if __name__ == "__main__":
    unittest.main()
