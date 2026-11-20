"""Bounded asynchronous station_events.csv: a client-side timeline of a run.

Rows are queued without blocking and written by one thread, so disk I/O never
touches the receive/command loop; a full queue drops rows and counts them.
"""
from __future__ import annotations

from pathlib import Path

# The tracker's bounded writer; reused rather than copied so both apps share one policy.
from tracker.diagnostics import _AsyncCsvLog

from .station import STATION_EVENT_FIELDS


class StationEventLog:
    def __init__(self, path: Path, capacity: int) -> None:
        self._log = _AsyncCsvLog(path, STATION_EVENT_FIELDS, capacity)

    def record(self, row: dict[str, object]) -> None:
        self._log.record(row)

    @property
    def dropped(self) -> int:
        return self._log.dropped

    def close(self) -> None:
        self._log.close()
