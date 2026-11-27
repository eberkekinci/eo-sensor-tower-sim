"""Tracking debug recording: bounded recorders, truth layout and the timing rule.

Importing this package is cheap; the tower recorder (`eo_debug.tower`) is imported
only when `--debug-tracking` is on.
"""
from .record_log import RecordLog, load_logging_bounds

#: Truth timing rule: which ground_truth.csv row matches a camera frame captured
#: at simulation time t (its capture step k = t / step).
#:
#: - The target's commanded pose is the one from row k - 1. The scene Supervisor
#:   places targets after a step returns, so a placement appears in the next
#:   rendered frame.
#: - The vehicle and sensor-head poses are the ones from row k. They are physics
#:   readbacks of the same state the camera rendered and the tower's encoders read.
#:
#: Measured with tools/validation/check_truth_alignment.py on 2026-11-21 (cameras
#: 1 and 3, sensor-head yaw against encoder pan); see
#: docs/reference/tracking-debug.md#truth-timing-rule.
TRUTH_TARGET_ROW_OFFSET_STEPS = -1
TRUTH_POSE_ROW_OFFSET_STEPS = 0
TRUTH_TIMING_RULE = "target_row_k-1_pose_row_k"

#: Target row offset of pose-tracked readbacks (city cars and pedestrians): the
#: pose Webots reports after step k is the one frame k shows. Measured with
#: check_truth_alignment.py on 2026-11-22: the drone's readback at row k equals
#: its commanded pose at row k - 1 within the 0.5 um rounding of the truth file
#: (8163 moving steps, 27 mm per step), and frame k shows commanded row k - 1.
TRUTH_READBACK_ROW_OFFSET_STEPS = 0

#: Target row offset per truth target class (eo_debug.target_extent records each
#: target's class in truth_targets.json). "fleet" rows are commanded poses,
#: "traffic" and "pedestrian" rows are readbacks. A class without an entry has
#: no measured rule; the analysis refuses to guess.
TRUTH_TARGET_ROW_OFFSET_BY_CLASS = {"fleet": TRUTH_TARGET_ROW_OFFSET_STEPS,
                                    "traffic": TRUTH_READBACK_ROW_OFFSET_STEPS,
                                    "pedestrian": TRUTH_READBACK_ROW_OFFSET_STEPS}


def truth_target_row_offset(target_class: str) -> int | None:
    """The measured truth row offset for a target class, or None if unmeasured."""
    return TRUTH_TARGET_ROW_OFFSET_BY_CLASS.get(target_class)


#: Where the Webots SUMO interface parks an unused pool slot (x of
#: [10000, 10*i, 0.5]; projects/default/controllers/sumo_supervisor). Truth rows
#: with a traffic slot this far out mean "no car in this slot".
SUMO_HIDDEN_X_M = 10000.0
SUMO_HIDDEN_TOLERANCE_M = 1.0

#: Fastest credible motion per target class between two truth rows. A larger
#: jump is a respawn (a SUMO slot given to a new car, a pedestrian restarting its
#: path), not motion: rates and continuity must not span it. Fleet motion is
#: closed-form and never jumps, so it has no entry.
TRUTH_MAX_SPEED_M_S_BY_CLASS = {"traffic": 60.0, "pedestrian": 10.0}

__all__ = ["RecordLog", "load_logging_bounds", "TRUTH_TIMING_RULE",
           "TRUTH_TARGET_ROW_OFFSET_STEPS", "TRUTH_POSE_ROW_OFFSET_STEPS", "TRUTH_READBACK_ROW_OFFSET_STEPS",
           "TRUTH_TARGET_ROW_OFFSET_BY_CLASS", "truth_target_row_offset",
           "SUMO_HIDDEN_X_M", "SUMO_HIDDEN_TOLERANCE_M", "TRUTH_MAX_SPEED_M_S_BY_CLASS"]
