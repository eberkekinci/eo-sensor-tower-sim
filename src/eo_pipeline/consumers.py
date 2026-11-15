'Transport-independent consumer interface and the worker threads that drive it.'

from __future__ import annotations

import threading
from dataclasses import dataclass
from typing import Any, Final, Protocol, runtime_checkable

from eo_acquisition.diagnostics import DiagnosticLog

from .queues import BoundedSampleQueue

# Pipeline diagnostic event names, table-driven so a typo cannot invent an event.
EVENT_WORKER_STARTED: Final = "consumer_worker_started"
EVENT_WORKER_STOPPED: Final = "consumer_worker_stopped"
EVENT_CONSUMER_ERROR: Final = "consumer_error"
EVENT_QUEUE_DROP: Final = "queue_drop_oldest"
EVENT_COMMAND_SUPERSEDED: Final = "command_superseded"
EVENT_SHUTDOWN_TIMEOUT: Final = "shutdown_join_timeout"


class ThreadSafeDiagnosticLog(DiagnosticLog):
    '`DiagnosticLog` guarded for use from several consumer threads.'

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._log_lock = threading.Lock()

    def record(self, *args: Any, **kwargs: Any) -> Any:
        with self._log_lock:
            return super().record(*args, **kwargs)

    def counters(self) -> dict[str, int]:
        with self._log_lock:
            return super().counters()

    def count(self, event: str) -> int:
        with self._log_lock:
            return super().count(event)


@runtime_checkable
class Consumer(Protocol):
    """What the pipeline requires of anything downstream of a queue."""

    def consume(self, sample: Any) -> None:
        """Handle one sample. Runs on a worker thread, never on the simulation loop."""

    def open(self) -> None:  # pragma: no cover - default no-op
        """Optional setup, called once before the first sample."""

    def close(self) -> None:  # pragma: no cover - default no-op
        """Optional teardown, called once after the worker stops."""


class ConsumerBase:
    """Convenience base supplying no-op `open()`/`close()`."""

    def consume(self, sample: Any) -> None:  # pragma: no cover - abstract
        raise NotImplementedError

    def open(self) -> None:
        return None

    def close(self) -> None:
        return None


@dataclass
class WorkerStats:
    """Per-worker counters."""

    stream: str
    consumed: int = 0
    errors: int = 0
    running: bool = False
    stopped_cleanly: bool = True

    def summary(self) -> str:
        return (
            f"{self.stream}: consumed={self.consumed} errors={self.errors} "
            f"running={self.running} clean_stop={self.stopped_cleanly}"
        )


class ConsumerWorker:
    """One thread draining one queue into one consumer."""

    def __init__(self, stream: str, queue: BoundedSampleQueue[Any], consumer: Consumer,
                 diagnostics: DiagnosticLog, poll_timeout_s: float = 0.05,
                 stop_on_consumer_error: bool = False) -> None:
        if poll_timeout_s <= 0:
            raise ValueError(f"{stream}: poll_timeout_s must be positive.")
        self.stream = stream
        self.queue = queue
        self.consumer = consumer
        self.diagnostics = diagnostics
        self.poll_timeout_s = poll_timeout_s
        self.stop_on_consumer_error = stop_on_consumer_error
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._consumed = 0
        self._errors = 0
        self._clean_stop = True
        self._lock = threading.Lock()

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError(f"{self.stream}: consumer worker already started.")
        self.consumer.open()
        # Not a daemon: shutdown is explicit and joined, so a worker cannot be
        # left running after the controller exits.
        self._thread = threading.Thread(target=self._run, name=f"consumer:{self.stream}",
                                        daemon=False)
        self._thread.start()
        self.diagnostics.record(0.0, self.stream, EVENT_WORKER_STARTED)

    def _run(self) -> None:
        while not self._stop.is_set():
            sample = self.queue.take(self.poll_timeout_s)
            if sample is None:
                # Timed out, or the queue closed and drained. Re-check the stop
                # flag; if the queue is closed there is nothing more coming.
                if self.queue.closed and len(self.queue) == 0:
                    break
                continue
            self._deliver(sample)
        # Drain whatever remains so a clean shutdown does not silently discard
        # samples the producer already handed over. This deliberately does NOT
        # re-check the stop flag: the flag is what ended the loop above, so
        # testing it here would abandon the backlog every time. The work is
        # bounded by one snapshot of a bounded queue, and a consumer slow enough
        # to overrun the join timeout is reported by `stop()` rather than hidden.
        for sample in self.queue.drain():
            self._deliver(sample)

    def _deliver(self, sample: Any) -> None:
        try:
            self.consumer.consume(sample)
        except Exception as error:  # noqa: BLE001 - counted and logged, never silent
            with self._lock:
                self._errors += 1
            meta = getattr(sample, "meta", None)
            self.diagnostics.record(
                getattr(meta, "sim_time_s", 0.0) or 0.0, self.stream, EVENT_CONSUMER_ERROR,
                f"{type(error).__name__}: {error}", seq=getattr(meta, "seq", None),
            )
            if self.stop_on_consumer_error:
                self._clean_stop = False
                self._stop.set()
            return
        with self._lock:
            self._consumed += 1

    def stop(self, timeout_s: float = 2.0) -> bool:
        """Signal the worker to stop and join it. Returns False if the join timed out."""
        self._stop.set()
        self.queue.close()
        thread, self._thread = self._thread, None
        if thread is None:
            return True
        thread.join(timeout_s)
        joined = not thread.is_alive()
        if not joined:
            self._clean_stop = False
            self.diagnostics.record(
                0.0, self.stream, EVENT_SHUTDOWN_TIMEOUT,
                f"worker did not exit within {timeout_s:.3f} s",
            )
        self.consumer.close()
        self.diagnostics.record(0.0, self.stream, EVENT_WORKER_STOPPED)
        return joined

    @property
    def running(self) -> bool:
        thread = self._thread
        return thread is not None and thread.is_alive()

    @property
    def stats(self) -> WorkerStats:
        with self._lock:
            return WorkerStats(self.stream, self._consumed, self._errors,
                               self.running, self._clean_stop)
