"""run_tracking_smoke: the aim and timing come from the fleet model and the tower geometry."""
import unittest

from tools.validation import run_tracking_smoke as smoke


class AimPlan(unittest.TestCase):
    def test_camera_3_aims_at_the_turn_point_before_its_dwell(self):
        plan = smoke.aim_plan()
        self.assertEqual(plan["turn_point_m"], [24.0, 10.0, 8.0])
        nudges = plan["nudges"]
        self.assertEqual(nudges.count(("pan", "1")), 23)      # left
        self.assertEqual(nudges.count(("tilt", "-1")), 16)    # up
        self.assertAlmostEqual(plan["pan_deg"], 22.88, delta=0.05)
        self.assertAlmostEqual(plan["elevation_deg"], 15.92, delta=0.05)
        ready = smoke.AIM_START_S + smoke.NUDGE_INTERVAL_S*len(nudges) + smoke.AIM_SETTLE_S
        self.assertGreater(plan["dwell_s"], ready)
        self.assertAlmostEqual(plan["dwell_s"], 21.93, delta=0.01)
        self.assertAlmostEqual(plan["station_at_s"], plan["dwell_s"] - smoke.ACQUIRE_LEAD_S)


if __name__ == "__main__":
    unittest.main()
