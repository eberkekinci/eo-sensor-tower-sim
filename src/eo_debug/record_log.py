"""Bounded CSV recorder: callers queue raw values, a writer thread formats them.

`append` is the only call on the producing thread (the simulation thread or a
sender worker). It appends a tuple the caller already built to a bounded deque:
no lock, no wakeup, no formatting, no wait. A full deque drops the row and counts
it. The writer thread polls the deque every `POLL_S`, formats the rows with
per-field specs and writes the CSV, yielding the GIL after every row so the
simulation thread never waits behind a long formatting run.

The recorder never raises into its producers or at shutdown: `close()` returns
statistics, and a recording with drops or a writer error is marked incomplete.
"""
from __future__ import annotations

import csv
import json
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable, Sequence, Union

Format = Union[str, Callable[[Any], str]]
#: Writer poll period. Rows wait at most this long; the producer never waits.
POLL_S = 0.01


def load_logging_bounds(root: Path) -> tuple[int, float]:
    """(queue capacity, join timeout s) from config/runtime.json, as CsvLog uses."""
    cfg = json.loads((Path(root) / "config/runtime.json").read_text(encoding="utf-8"))
    capacity, timeout = cfg["logging_queue_capacity"], cfg["logging_join_timeout_s"]
    if type(capacity) is not int or capacity < 1 or not 0 < timeout <= 30:
        raise ValueError("Invalid runtime logging bounds")
    return capacity, float(timeout)


def _formatter(spec: Format) -> Callable[[Any], str]:
    if callable(spec):
        return spec
    if not isinstance(spec, str):
        raise TypeError(f"format must be a format spec string or a callable, got {spec!r}")
    return lambda value: format(value, spec)


class RecordLog:
    """One CSV file fed with tuples of raw values, one value per field.

    `formats[i]` is a format spec (``".6f"``, ``"d"``, ``""``) or a callable
    returning the text for field ``i``. None is written as an empty field. A value
    the spec cannot format (a controller returning a string where a number was
    expected, say) is written with ``str()`` and counted, never raised.
    """

    def __init__(self, path: Path, fields: Sequence[str], formats: Sequence[Format], *,
                 capacity: int, join_timeout_s: float, multi_producer: bool = False) -> None:
        if len(fields) != len(formats):
            raise ValueError(f"{path.name}: {len(fields)} fields but {len(formats)} formats")
        if type(capacity) is not int or capacity < 1 or not 0 < join_timeout_s <= 30:
            raise ValueError("RecordLog needs a positive capacity and a join timeout in (0, 30] s")
        self.path = Path(path)
        self.fields = tuple(fields)
        self._formatters = tuple(_formatter(spec) for spec in formats)
        self.join_timeout_s = join_timeout_s
        self.capacity = capacity
        self._rows: deque = deque()
        # deque.append is atomic, so one producer thread needs no lock. Several
        # producers (the camera sender workers) share a lock for the counters.
        self._lock = threading.Lock() if multi_producer else None
        self._stop = False
        self.appended = 0
        self.dropped = 0
        self.append_total_ns = 0
        self.append_max_ns = 0
        self.rows_written = 0
        self.format_fallbacks = 0
        self.error: str | None = None
        self.closed = False
        self._thread = threading.Thread(target=self._run, name="record:" + self.path.name,
                                        daemon=True)
        self._thread.start()

    # -- producer side ---------------------------------------------------------
    def append(self, row: tuple) -> None:
        start = time.perf_counter_ns()
        rows = self._rows
        dropped = self.closed or self.error is not None or len(rows) >= self.capacity
        if not dropped:
            rows.append(row)
        elapsed = time.perf_counter_ns() - start
        if self._lock is None:
            self._count(dropped, elapsed)
        else:
            with self._lock:
                self._count(dropped, elapsed)

    def _count(self, dropped: bool, elapsed: int) -> None:
        self.appended += 1
        if dropped:
            self.dropped += 1
        self.append_total_ns += elapsed
        if elapsed > self.append_max_ns:
            self.append_max_ns = elapsed

    # -- writer thread -----------------------------------------------------------
    def _format(self, row: tuple) -> list[str]:
        if len(row) != len(self._formatters):
            raise ValueError(f"{self.path.name}: row has {len(row)} values for "
                             f"{len(self._formatters)} fields")
        out = []
        for value, formatter in zip(row, self._formatters):
            if value is None:
                out.append("")
                continue
            try:
                out.append(formatter(value))
            except (TypeError, ValueError):
                self.format_fallbacks += 1
                out.append(str(value))
        return out

    def _run(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.writer(handle, lineterminator="\n")
                writer.writerow(self.fields)
                rows = self._rows
                while True:
                    stopping = self._stop
                    while rows:
                        writer.writerow(self._format(rows.popleft()))
                        self.rows_written += 1
                        time.sleep(0)  # yield the GIL to the simulation thread
                    if stopping:
                        break
                    time.sleep(POLL_S)
        except Exception as error:  # recorded, never raised into producers
            self.error = f"{type(error).__name__}: {error}"

    # -- shutdown --------------------------------------------------------------
    def close(self) -> dict[str, Any]:
        """Stop the writer after it drains the rows; return the statistics."""
        if not self.closed:
            self.closed = True  # later appends count as drops
            self._stop = True
            self._thread.join(self.join_timeout_s)
            if self._thread.is_alive() and self.error is None:
                self.error = f"writer did not finish within {self.join_timeout_s:g} s"
        return self.stats()

    def stats(self) -> dict[str, Any]:
        appended, dropped = self.appended, self.dropped
        total, peak = self.append_total_ns, self.append_max_ns
        return {
            "file": self.path.name,
            "rows_appended": appended,
            "rows_written": self.rows_written,
            "dropped": dropped,
            "format_fallbacks": self.format_fallbacks,
            "error": self.error,
            "complete": (self.closed and self.error is None and dropped == 0
                         and self.rows_written == appended),
            "append_mean_ns": round(total / appended, 1) if appended else None,
            "append_max_ns": peak,
            "append_total_ns": total,
        }
