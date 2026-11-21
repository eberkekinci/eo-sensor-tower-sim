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

__all__ = ["RecordLog", "load_logging_bounds", "TRUTH_TIMING_RULE",
           "TRUTH_TARGET_ROW_OFFSET_STEPS", "TRUTH_POSE_ROW_OFFSET_STEPS"]
