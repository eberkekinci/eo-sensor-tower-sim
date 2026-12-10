"""ground_truth.csv layout: field names, format specs and raw row values.

The scene Supervisor reads poses on the simulation thread and queues the raw
floats from `truth_values`; the RecordLog writer applies `truth_layout`'s format
specs. The text is byte-identical to the former per-step f-string formatting
(tests/test_debug_recording.py keeps a copy of that code as the reference).
Field meanings: docs/tutorials/create-a-world.md#truth-fields.
"""
from __future__ import annotations

import math
from typing import Any, Iterable, Sequence

Pose = tuple[Sequence[float], Sequence[float]]  # (position xyz, 3x3 orientation row-major)
_AXES = ("x", "y", "z")


def sensor_head_label(tower: str, first: bool) -> str:
    """A tower's sensor-head truth label: `sensor_head` for the first tower (so a
    one-tower run's columns are unchanged), `<tower>_sensor_head` for the others."""
    return "sensor_head" if first else f"{tower}_sensor_head"


def truth_layout(pose_labels: Sequence[str], member_ids: Sequence[str],
                 traffic_indices: Sequence[int],
                 pedestrian_indices: Sequence[int],
                 readback_ids: Sequence[str] = ()) -> tuple[list[str], list[str]]:
    """(fields, format specs) in row order.

    `readback_ids`: fleet members whose pose-tracked readback (the pose Webots
    reports after the step, as recorded for cars and pedestrians) is recorded
    next to the commanded pose, as `<id>_readback_*` pose-label columns.
    """
    fields, formats = ["sim_time_s"], [".6f"]
    for label in pose_labels:
        fields += [f"{label}_{axis}_m" for axis in _AXES]
        formats += [".9f"] * 3
        fields += [f"{label}_r{row}c{column}" for row in range(3) for column in range(3)]
        formats += [".12f"] * 9
    for member_id in member_ids:
        fields += [f"{member_id}_{axis}_m" for axis in _AXES]
        formats += [".6f"] * 3
        fields += [f"{member_id}_{name}_deg" for name in ("yaw", "pitch", "bank")]
        fields += [f"{member_id}_speed_m_s", f"{member_id}_slant_range_m"]
        formats += [".4f"] * 5
    for member_id in readback_ids:
        fields += [f"{member_id}_readback_{axis}_m" for axis in _AXES]
        formats += [".9f"] * 3
        fields += [f"{member_id}_readback_r{row}c{column}" for row in range(3) for column in range(3)]
        formats += [".12f"] * 9
    for prefix, indices in (("sumo_vehicle", traffic_indices), ("pedestrian", pedestrian_indices)):
        for index in indices:
            fields += [f"{prefix}{index}_{axis}_m" for axis in _AXES]
            fields.append(f"{prefix}{index}_yaw_deg")
            formats += [".6f"] * 3 + [".4f"]
    return fields, formats


def truth_values(now: float, poses: Iterable[Pose], member_states: Iterable[Any],
                 traffic: Iterable[Pose], pedestrians: Iterable[Pose],
                 readbacks: Iterable[Pose] = ()) -> tuple[float, ...]:
    """One row of raw values in `truth_layout` order (no string work).

    `traffic` and `pedestrians` are (position, (r00, r10)): the yaw needs only those
    two orientation entries, so the scene reads no more of the tracked pose.
    """
    row: list[float] = [now]
    for position, orientation in poses:
        row += position
        row += orientation
    for state in member_states:
        row += state.position_m
        row += (math.degrees(state.yaw_rad), math.degrees(state.pitch_rad),
                math.degrees(state.bank_rad), state.speed_m_s,
                math.sqrt(sum(value*value for value in state.position_m)))
    for position, orientation in readbacks:
        row += position
        row += orientation
    for position, (r00, r10) in (*traffic, *pedestrians):
        row += position
        row.append(math.degrees(math.atan2(r10, r00)))
    return tuple(row)
