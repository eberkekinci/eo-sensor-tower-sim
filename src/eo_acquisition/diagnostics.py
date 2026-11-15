'Structured diagnostic logging for the acquisition layer.'

from __future__ import annotations

import csv
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path
from typing import Final, Iterable

DEFAULT_CAPACITY: Final = 4096

# Event names. Table-driven so a typo cannot silently create a new event class.
EVENT_STARTUP: Final = "startup"
EVENT_DEVICE_ENABLED: Final = "device_enabled"
EVENT_MISSED_UPDATE: Final = "missed_update"
EVENT_DUPLICATE_FRAME: Final = "duplicate_frame"
EVENT_RATE_APPLIED: Final = "rate_setpoint_applied"
EVENT_RATE_REJECTED: Final = "rate_setpoint_rejected"
EVENT_FOV_APPLIED: Final = "fov_applied"
EVENT_FOV_REJECTED: Final = "fov_rejected"
EVENT_INTERPOLATION_UNAVAILABLE: Final = "interpolation_unavailable"
EVENT_LRF_OUT_OF_RANGE: Final = "lrf_out_of_configured_range"


@dataclass(frozen=True)
class DiagnosticRecord:
    """One structured diagnostic event."""

    sim_time_s: float
    stream: str
    event: str
    seq: int | None
    detail: str


class DiagnosticLog:
    """Bounded, in-memory structured log with per-event counters."""

    FIELDNAMES: Final = ("sim_time_s", "stream", "event", "seq", "detail")

    def __init__(self, name: str, capacity: int = DEFAULT_CAPACITY, echo: bool = True) -> None:
        if capacity <= 0:
            raise ValueError("DiagnosticLog capacity must be positive.")
        self.name = name
        self.echo = echo
        self._records: deque[DiagnosticRecord] = deque(maxlen=capacity)
        self._counts: Counter[str] = Counter()
        self._dropped = 0

    def record(self, sim_time_s: float, stream: str, event: str,
               detail: str = "", seq: int | None = None) -> DiagnosticRecord:
        """Append one event. Oldest records are dropped once capacity is reached."""
        entry = DiagnosticRecord(sim_time_s, stream, event, seq, detail)
        if len(self._records) == self._records.maxlen:
            self._dropped += 1
        self._records.append(entry)
        self._counts[event] += 1
        if self.echo:
            print(f"[{self.name}] t={sim_time_s:9.3f}s {stream:<28} {event}"
                  f"{'' if seq is None else f' seq={seq}'}{f': {detail}' if detail else ''}")
        return entry

    @property
    def records(self) -> tuple[DiagnosticRecord, ...]:
        return tuple(self._records)

    @property
    def dropped_records(self) -> int:
        """Records evicted by the capacity bound; the counters still include them."""
        return self._dropped

    def count(self, event: str) -> int:
        return self._counts[event]

    def counters(self) -> dict[str, int]:
        return dict(self._counts)

    def write_csv(self, path: Path) -> None:
        """Flush the retained records. Call after the measurement window, not during."""
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=self.FIELDNAMES, lineterminator="\n")
            writer.writeheader()
            for entry in self._records:
                writer.writerow({
                    "sim_time_s": f"{entry.sim_time_s:.6f}",
                    "stream": entry.stream,
                    "event": entry.event,
                    "seq": "" if entry.seq is None else entry.seq,
                    "detail": entry.detail,
                })

    def summary_lines(self) -> Iterable[str]:
        yield f"diagnostic events retained: {len(self._records)} (evicted: {self._dropped})"
        for event, count in sorted(self._counts.items()):
            yield f"  {event}: {count}"
