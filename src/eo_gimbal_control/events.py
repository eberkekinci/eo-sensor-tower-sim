'EO diagnostic event names.'

from __future__ import annotations

from typing import Final

STREAM_GIMBAL_COMMAND: Final = "gimbal_command"

EVENT_COMMAND_ACCEPTED: Final = "command_accepted"
EVENT_COMMAND_REJECTED: Final = "command_rejected"
EVENT_STARTUP_ZERO: Final = "startup_zero"
EVENT_FIRST_MOVEMENT_COMMAND: Final = "first_movement_command"
EVENT_TIMEOUT_DECAY_STARTED: Final = "timeout_decay_started"
EVENT_TIMEOUT_DECAY_COMPLETE: Final = "timeout_decay_complete"
EVENT_STOP_LATCHED: Final = "stop_latched"
EVENT_STOP_RELEASED: Final = "stop_released"
EVENT_CENTER_STARTED: Final = "center_started"
EVENT_CENTER_COMPLETE: Final = "center_complete"
EVENT_LIMIT_STATE_CHANGED: Final = "limit_state_changed"
EVENT_LIMIT_CLAMPED: Final = "limit_clamped"

EVENT_NAMES: Final = (
    EVENT_COMMAND_ACCEPTED,
    EVENT_COMMAND_REJECTED,
    EVENT_STARTUP_ZERO,
    EVENT_FIRST_MOVEMENT_COMMAND,
    EVENT_TIMEOUT_DECAY_STARTED,
    EVENT_TIMEOUT_DECAY_COMPLETE,
    EVENT_STOP_LATCHED,
    EVENT_STOP_RELEASED,
    EVENT_CENTER_STARTED,
    EVENT_CENTER_COMPLETE,
    EVENT_LIMIT_STATE_CHANGED,
    EVENT_LIMIT_CLAMPED,
)
