"""Pace one network sender after the shared emitter releases its batch."""

from __future__ import annotations

import time
from typing import Any, Callable

from eo_runtime.host import monotonic_ns as host_monotonic_ns

from .consumers import Consumer


class PacedConsumer:
    """Keep consecutive sends on one stream apart without blocking Webots steps.

    The pipeline gives each consumer its own worker thread. Waiting here cannot
    stall the simulation loop or another stream. The interval starts after the
    preceding send finishes, so delayed worker wakeups never trigger a burst.
    """

    def __init__(self, delegate: Consumer, min_spacing_ns: int,
                 clock: Callable[[], int] = host_monotonic_ns,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        if min_spacing_ns <= 0:
            raise ValueError("paced consumer spacing must be positive.")
        self.delegate = delegate
        self.min_spacing_ns = min_spacing_ns
        self._clock = clock
        self._sleep = sleep
        self._last_completion_ns: int | None = None

    def open(self) -> None:
        self.delegate.open()

    def consume(self, sample: Any) -> None:
        previous = self._last_completion_ns
        if previous is not None:
            remaining = previous + self.min_spacing_ns - self._clock()
            if remaining > 0:
                self._sleep(remaining / 1_000_000_000)
        try:
            self.delegate.consume(sample)
        finally:
            self._last_completion_ns = self._clock()

    def close(self) -> None:
        self.delegate.close()
