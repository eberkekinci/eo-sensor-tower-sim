'The producer/consumer boundary itself: one place the simulation loop hands off.'

from __future__ import annotations

from pathlib import Path
from typing import Any, Final, Iterable, Mapping

from eo_acquisition.diagnostics import DiagnosticLog

from .config import PipelineConfig
from .consumers import (
    EVENT_COMMAND_SUPERSEDED,
    EVENT_QUEUE_DROP,
    Consumer,
    ConsumerWorker,
    ThreadSafeDiagnosticLog,
    WorkerStats,
)
from .queues import BoundedSampleQueue, LatestValueSlot, QueueStats, SlotStats

COMMAND_SLOT_NAME: Final = "movement_command"

EVENT_QUEUE_DROP_RECOVERED: Final = "queue_drop_recovered"


class PipelineError(RuntimeError):
    """Raised on misuse of the pipeline: unknown stream, double start, publish after shutdown."""


class DataPipeline:
    """Bounded, nonblocking hand-off from the simulation loop to consumer threads."""

    def __init__(self, config: PipelineConfig, diagnostics: DiagnosticLog | None = None) -> None:
        self.config = config
        self.diagnostics = diagnostics or ThreadSafeDiagnosticLog(
            "pipeline", capacity=config.diagnostics_capacity, echo=config.diagnostics_echo,
        )
        self._queues: dict[str, BoundedSampleQueue[Any]] = {
            stream: BoundedSampleQueue(stream, settings.capacity, settings.policy)
            for stream, settings in config.queues.items()
        }
        self._workers: dict[str, ConsumerWorker] = {}
        self._command_slot: LatestValueSlot[Any] = LatestValueSlot(COMMAND_SLOT_NAME)
        # Edge detection for drop diagnostics; see the module docstring.
        self._dropping: dict[str, bool] = {stream: False for stream in self._queues}
        self._started = False
        self._shut_down = False

    # -- wiring --------------------------------------------------------------
    def register_consumer(self, stream: str, consumer: Consumer) -> ConsumerWorker:
        """Attach one consumer to one stream. One consumer per stream."""
        if self._started:
            raise PipelineError(f"{stream}: cannot register a consumer after start().")
        if stream not in self._queues:
            raise PipelineError(
                f"unknown stream {stream!r}; configured: {', '.join(sorted(self._queues))}."
            )
        if stream in self._workers:
            raise PipelineError(f"{stream}: a consumer is already registered.")
        worker = ConsumerWorker(
            stream=stream,
            queue=self._queues[stream],
            consumer=consumer,
            diagnostics=self.diagnostics,
            poll_timeout_s=self.config.worker_poll_timeout_s,
            stop_on_consumer_error=self.config.stop_on_consumer_error,
        )
        self._workers[stream] = worker
        return worker

    def start(self) -> None:
        if self._started:
            raise PipelineError("pipeline already started.")
        self._started = True
        for worker in self._workers.values():
            worker.start()

    # -- producer side (simulation loop) ------------------------------------
    def publish(self, stream: str, sample: Any) -> bool:
        """Hand one sample to its queue. Returns False if an older sample was dropped.

        Called from the simulation loop. Constant time, never waits on a consumer.
        """
        queue = self._queues.get(stream)
        if queue is None:
            raise PipelineError(
                f"unknown stream {stream!r}; configured: {', '.join(sorted(self._queues))}."
            )
        admitted = queue.publish(sample)
        if not admitted:
            if not self._dropping[stream]:
                self._dropping[stream] = True
                meta = getattr(sample, "meta", None)
                self.diagnostics.record(
                    getattr(meta, "sim_time_s", 0.0) or 0.0, stream, EVENT_QUEUE_DROP,
                    f"queue full at capacity {queue.capacity}; dropping oldest",
                    seq=getattr(meta, "seq", None),
                )
        elif self._dropping[stream]:
            self._dropping[stream] = False
            meta = getattr(sample, "meta", None)
            self.diagnostics.record(
                getattr(meta, "sim_time_s", 0.0) or 0.0, stream, EVENT_QUEUE_DROP_RECOVERED,
                f"consumer caught up; {queue.stats.dropped_oldest} dropped so far",
                seq=getattr(meta, "seq", None),
            )
        return admitted

    def offer_command(self, command: Any) -> bool:
        """Store one incoming command, superseding any unread one. Never queues."""
        accepted = self._command_slot.offer(command)
        if not accepted and self.config.command_count_superseded:
            self.diagnostics.record(
                getattr(command, "sim_timestamp", 0.0) or 0.0, COMMAND_SLOT_NAME,
                EVENT_COMMAND_SUPERSEDED, "previous command replaced before it was read",
            )
        return accepted

    def latest_command(self) -> Any | None:
        """The most recent command, or None. No backlog exists, so none is replayed."""
        return self._command_slot.peek()

    # -- introspection -------------------------------------------------------
    def queue(self, stream: str) -> BoundedSampleQueue[Any]:
        try:
            return self._queues[stream]
        except KeyError:
            raise PipelineError(f"unknown stream {stream!r}.") from None

    def queue_stats(self) -> dict[str, QueueStats]:
        return {stream: queue.stats for stream, queue in self._queues.items()}

    def worker_stats(self) -> dict[str, WorkerStats]:
        return {stream: worker.stats for stream, worker in self._workers.items()}

    def command_stats(self) -> SlotStats:
        return self._command_slot.stats

    def report_lines(self) -> Iterable[str]:
        yield "queues:"
        for stats in self.queue_stats().values():
            yield f"  {stats.summary()}"
        yield "consumers:"
        for stats in self.worker_stats().values():
            yield f"  {stats.summary()}"
        yield f"commands: {self.command_stats().summary()}"

    def write_stats_csv(self, path: Path) -> None:
        """Write per-stream queue counters. Called after a run, never during."""
        import csv

        fields = ("stream", "capacity", "published", "delivered", "dropped_oldest",
                  "drop_fraction", "high_water_mark", "depth",
                  "first_dropped_seq", "last_dropped_seq", "consumed", "consumer_errors")
        workers = self.worker_stats()
        with Path(path).open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields, lineterminator="\n")
            writer.writeheader()
            for stream, stats in sorted(self.queue_stats().items()):
                worker = workers.get(stream)
                writer.writerow({
                    "stream": stream,
                    "capacity": stats.capacity,
                    "published": stats.published,
                    "delivered": stats.delivered,
                    "dropped_oldest": stats.dropped_oldest,
                    "drop_fraction": f"{stats.drop_fraction:.6f}",
                    "high_water_mark": stats.high_water_mark,
                    "depth": stats.depth,
                    "first_dropped_seq": "" if stats.first_dropped_seq is None
                                         else stats.first_dropped_seq,
                    "last_dropped_seq": "" if stats.last_dropped_seq is None
                                        else stats.last_dropped_seq,
                    "consumed": "" if worker is None else worker.consumed,
                    "consumer_errors": "" if worker is None else worker.errors,
                })

    # -- shutdown ------------------------------------------------------------
    def shutdown(self, timeout_s: float | None = None) -> bool:
        """Stop every worker and close every queue. Returns True if all joined cleanly.

        Idempotent, and safe to call after a consumer has already failed.
        """
        if self._shut_down:
            return True
        self._shut_down = True
        limit = self.config.shutdown_join_timeout_s if timeout_s is None else timeout_s
        clean = True
        for worker in self._workers.values():
            clean = worker.stop(limit) and clean
        for queue in self._queues.values():
            queue.close()
        return clean

    def __enter__(self) -> "DataPipeline":
        self.start()
        return self

    def __exit__(self, *exc: Any) -> None:
        self.shutdown()
