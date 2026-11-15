'Unit tests for the EO transport-independent producer/consumer layer.'

from __future__ import annotations

import copy
import sys
import threading
import time
import unittest
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_acquisition.samples import Provenance, SampleMeta  # noqa: E402
from eo_pipeline import (  # noqa: E402
    REQUIRED_STREAMS,
    BoundedSampleQueue,
    ConsumerBase,
    DataPipeline,
    LatestValueSlot,
    PipelineConfigError,
    PipelineError,
    QueueClosed,
    ThreadSafeDiagnosticLog,
    build_pipeline_config,
    load_pipeline_config,
)
from eo_pipeline.consumers import EVENT_CONSUMER_ERROR, EVENT_QUEUE_DROP  # noqa: E402

CONFIG_DIR = ROOT / "config"
PROJECT_ROOT = ROOT


@dataclass(frozen=True)
class FakeSample:
    """Minimal stand-in carrying the metadata the pipeline must preserve."""

    meta: SampleMeta
    payload: int = 0


def sample(stream: str, seq: int, sim_time_s: float | None = None) -> FakeSample:
    return FakeSample(
        meta=SampleMeta(
            stream=stream, seq=seq,
            sim_time_s=seq * 0.008 if sim_time_s is None else sim_time_s,
            provenance=Provenance.NATIVE,
        ),
        payload=seq,
    )


class RecordingConsumer(ConsumerBase):
    """Consumer that records what it received, optionally stalling or failing."""

    def __init__(self, delay_s: float = 0.0, fail_every: int = 0,
                 stall_event: threading.Event | None = None) -> None:
        self.received: list[FakeSample] = []
        self.delay_s = delay_s
        self.fail_every = fail_every
        self.stall_event = stall_event
        self.opened = False
        self.closed = False
        self._lock = threading.Lock()

    def open(self) -> None:
        self.opened = True

    def close(self) -> None:
        self.closed = True

    def consume(self, item: FakeSample) -> None:
        if self.stall_event is not None:
            # Block until released; this is the deliberate slow-consumer stall.
            self.stall_event.wait()
        if self.delay_s:
            time.sleep(self.delay_s)
        with self._lock:
            self.received.append(item)
            count = len(self.received)
        if self.fail_every and count % self.fail_every == 0:
            raise RuntimeError(f"deliberate consumer failure on sample {count}")

    @property
    def sequences(self) -> list[int]:
        with self._lock:
            return [item.meta.seq for item in self.received]


def load_config():
    return load_pipeline_config(PROJECT_ROOT)


class BoundedQueueTests(unittest.TestCase):
    """Queue capacity, drop-oldest ordering, and counters."""

    def test_rejects_nonpositive_capacity(self) -> None:
        with self.assertRaises(ValueError):
            BoundedSampleQueue("s", 0)

    def test_rejects_unknown_policy(self) -> None:
        with self.assertRaisesRegex(ValueError, "unsupported queue policy"):
            BoundedSampleQueue("s", 4, policy="block")

    def test_never_exceeds_capacity(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 4)
        for seq in range(100):
            queue.publish(sample("cam1_rgb", seq))
            self.assertLessEqual(len(queue), 4)
        self.assertEqual(len(queue), 4)

    def test_drops_the_oldest_not_the_newest(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 3)
        for seq in range(10):
            queue.publish(sample("cam1_rgb", seq))
        remaining = [item.meta.seq for item in queue.drain()]
        # The three NEWEST survive; the consumer falls behind in time rather
        # than being fed stale frames.
        self.assertEqual(remaining, [7, 8, 9])

    def test_counts_drops_and_records_dropped_sequences(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 2)
        for seq in range(6):
            queue.publish(sample("cam1_rgb", seq))
        stats = queue.stats
        self.assertEqual(stats.published, 6)
        self.assertEqual(stats.dropped_oldest, 4)
        self.assertEqual(stats.first_dropped_seq, 0)
        self.assertEqual(stats.last_dropped_seq, 3)
        self.assertEqual(stats.high_water_mark, 2)
        self.assertAlmostEqual(stats.drop_fraction, 4 / 6)

    def test_publish_reports_whether_a_drop_occurred(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 2)
        self.assertTrue(queue.publish(sample("cam1_rgb", 0)))
        self.assertTrue(queue.publish(sample("cam1_rgb", 1)))
        self.assertFalse(queue.publish(sample("cam1_rgb", 2)))

    def test_take_returns_none_on_timeout(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 2)
        self.assertIsNone(queue.take(0.01))

    def test_publish_after_close_raises(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 2)
        queue.close()
        with self.assertRaises(QueueClosed):
            queue.publish(sample("cam1_rgb", 0))

    def test_metadata_survives_the_queue_unchanged(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("payload_imu", 8)
        original = sample("payload_imu", 41, sim_time_s=0.328)
        queue.publish(original)
        delivered = queue.take(0.1)
        assert delivered is not None
        self.assertEqual(delivered.meta.seq, 41)
        self.assertEqual(delivered.meta.sim_time_s, 0.328)
        self.assertEqual(delivered.meta.stream, "payload_imu")
        self.assertEqual(delivered.meta.provenance, Provenance.NATIVE)


class ProducerNonBlockingTests(unittest.TestCase):
    """The producer must not wait on a consumer, a full queue, or a stalled worker."""

    def test_publish_to_a_full_queue_is_bounded_and_fast(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 4)
        for seq in range(4):
            queue.publish(sample("cam1_rgb", seq))
        # Every publish below overflows. None may wait for space.
        worst_ns = 0
        for seq in range(4, 500):
            start = time.perf_counter_ns()
            queue.publish(sample("cam1_rgb", seq))
            worst_ns = max(worst_ns, time.perf_counter_ns() - start)
        # Generous bound: the point is "does not wait", not a performance target.
        # A blocking implementation would sit here until a consumer drained it.
        self.assertLess(worst_ns / 1e6, 5.0, "publish blocked on a full queue")

    def test_publish_does_not_wait_for_a_stalled_consumer(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        stall = threading.Event()
        consumer = RecordingConsumer(stall_event=stall)
        pipeline.register_consumer("cam1_rgb", consumer)
        pipeline.start()
        try:
            worst_ns = 0
            for seq in range(200):
                start = time.perf_counter_ns()
                pipeline.publish("cam1_rgb", sample("cam1_rgb", seq))
                worst_ns = max(worst_ns, time.perf_counter_ns() - start)
            self.assertLess(worst_ns / 1e6, 5.0,
                            "publish blocked while the consumer was stalled")
        finally:
            stall.set()
            pipeline.shutdown()


class SlowConsumerTests(unittest.TestCase):
    """Deliberately stalled consumers must cause bounded loss, never a stalled producer."""

    def test_stalled_camera_consumer_loses_only_bounded_frames(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        stall = threading.Event()
        consumer = RecordingConsumer(stall_event=stall)
        pipeline.register_consumer("cam1_rgb", consumer)
        pipeline.start()
        try:
            for seq in range(100):
                pipeline.publish("cam1_rgb", sample("cam1_rgb", seq))
            stats = pipeline.queue_stats()["cam1_rgb"]
            capacity = config.queue_for("cam1_rgb").capacity
            self.assertEqual(stats.published, 100)
            # Loss is bounded by what the queue could not hold, and the queue
            # never grew past its configured capacity.
            self.assertLessEqual(stats.depth, capacity)
            self.assertGreaterEqual(stats.dropped_oldest, 100 - capacity - 1)
            self.assertEqual(stats.high_water_mark, capacity)
        finally:
            stall.set()
            pipeline.shutdown()

    def test_drops_appear_as_sequence_gaps(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        consumer = RecordingConsumer()
        pipeline.register_consumer("cam1_rgb", consumer)
        capacity = config.queue_for("cam1_rgb").capacity
        # Fill beyond capacity BEFORE starting the worker, so drops are deterministic.
        for seq in range(20):
            pipeline.publish("cam1_rgb", sample("cam1_rgb", seq))
        pipeline.start()
        try:
            deadline = time.monotonic() + 2.0
            while len(consumer.sequences) < capacity and time.monotonic() < deadline:
                time.sleep(0.005)
            received = consumer.sequences
            self.assertEqual(received, list(range(20 - capacity, 20)))
            # The gap is visible: the first delivered sequence is not 0.
            self.assertNotEqual(received[0], 0)
        finally:
            pipeline.shutdown()

    def test_a_slow_consumer_on_one_stream_does_not_affect_another(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        stall = threading.Event()
        slow = RecordingConsumer(stall_event=stall)
        fast = RecordingConsumer()
        pipeline.register_consumer("cam1_rgb", slow)
        pipeline.register_consumer("payload_imu", fast)
        pipeline.start()
        try:
            for seq in range(50):
                pipeline.publish("cam1_rgb", sample("cam1_rgb", seq))
                pipeline.publish("payload_imu", sample("payload_imu", seq))
            deadline = time.monotonic() + 2.0
            while len(fast.sequences) < 50 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(fast.sequences, list(range(50)))
            self.assertEqual(pipeline.queue_stats()["payload_imu"].dropped_oldest, 0)
        finally:
            stall.set()
            pipeline.shutdown()

    def test_drop_onset_is_recorded_once_not_per_dropped_frame(self) -> None:
        config = load_config()
        diagnostics = ThreadSafeDiagnosticLog("test", capacity=256, echo=False)
        pipeline = DataPipeline(config, diagnostics)
        stall = threading.Event()
        pipeline.register_consumer("cam1_rgb", RecordingConsumer(stall_event=stall))
        pipeline.start()
        try:
            for seq in range(200):
                pipeline.publish("cam1_rgb", sample("cam1_rgb", seq))
            # ~195 drops, but the simulation loop must not pay for 195 log records.
            self.assertEqual(diagnostics.count(EVENT_QUEUE_DROP), 1)
            self.assertGreater(pipeline.queue_stats()["cam1_rgb"].dropped_oldest, 100)
        finally:
            stall.set()
            pipeline.shutdown()


class CommandSlotTests(unittest.TestCase):
    """Latest-valid-command-wins: no backlog exists, so none can be replayed."""

    def test_offer_overwrites_and_counts_supersession(self) -> None:
        slot: LatestValueSlot[str] = LatestValueSlot("cmd")
        self.assertTrue(slot.offer("a"))
        self.assertFalse(slot.offer("b"))     # superseded an unread value
        self.assertEqual(slot.peek(), "b")
        stats = slot.stats
        self.assertEqual(stats.offered, 2)
        self.assertEqual(stats.superseded, 1)

    def test_peek_does_not_consume(self) -> None:
        slot: LatestValueSlot[str] = LatestValueSlot("cmd")
        slot.offer("a")
        self.assertEqual(slot.peek(), "a")
        # A command stays in effect until superseded or stale; expiry is the
        # safety layer's responsibility.
        self.assertEqual(slot.peek(), "a")

    def test_a_backlog_of_commands_is_not_replayed(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        for index in range(500):
            pipeline.offer_command(f"command-{index}")
        # Only the newest survives; the 499 superseded ones cannot be applied.
        self.assertEqual(pipeline.latest_command(), "command-499")
        stats = pipeline.command_stats()
        self.assertEqual(stats.offered, 500)
        self.assertEqual(stats.superseded, 499)

    def test_latest_command_is_none_before_any_arrives(self) -> None:
        pipeline = DataPipeline(load_config())
        self.assertIsNone(pipeline.latest_command())


class ConsumerFailureTests(unittest.TestCase):
    """A failing consumer is counted and logged, never silent and never fatal."""

    def test_worker_survives_a_raising_consumer(self) -> None:
        config = load_config()
        diagnostics = ThreadSafeDiagnosticLog("test", capacity=256, echo=False)
        pipeline = DataPipeline(config, diagnostics)
        consumer = RecordingConsumer(fail_every=2)
        pipeline.register_consumer("payload_imu", consumer)
        pipeline.start()
        try:
            for seq in range(20):
                pipeline.publish("payload_imu", sample("payload_imu", seq))
            deadline = time.monotonic() + 2.0
            while len(consumer.sequences) < 20 and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(len(consumer.sequences), 20)
            stats = pipeline.worker_stats()["payload_imu"]
            self.assertEqual(stats.errors, 10)
            self.assertEqual(diagnostics.count(EVENT_CONSUMER_ERROR), 10)
            self.assertTrue(stats.running, "worker died on a consumer exception")
        finally:
            pipeline.shutdown()

    def test_consumer_error_records_stream_and_sequence(self) -> None:
        config = load_config()
        diagnostics = ThreadSafeDiagnosticLog("test", capacity=256, echo=False)
        pipeline = DataPipeline(config, diagnostics)
        pipeline.register_consumer("lrf_range", RecordingConsumer(fail_every=1))
        pipeline.start()
        try:
            pipeline.publish("lrf_range", sample("lrf_range", 7))
            deadline = time.monotonic() + 2.0
            while diagnostics.count(EVENT_CONSUMER_ERROR) == 0 and time.monotonic() < deadline:
                time.sleep(0.005)
            errors = [r for r in diagnostics.records if r.event == EVENT_CONSUMER_ERROR]
            self.assertEqual(len(errors), 1)
            self.assertEqual(errors[0].stream, "lrf_range")
            self.assertEqual(errors[0].seq, 7)
            self.assertIn("deliberate consumer failure", errors[0].detail)
        finally:
            pipeline.shutdown()


class ShutdownTests(unittest.TestCase):
    """Shutdown must be controlled and must not deadlock."""

    def test_shutdown_joins_every_worker(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        consumers = {}
        for stream in ("cam1_rgb", "payload_imu", "lrf_range"):
            consumers[stream] = RecordingConsumer()
            pipeline.register_consumer(stream, consumers[stream])
        pipeline.start()
        for seq in range(10):
            for stream in consumers:
                pipeline.publish(stream, sample(stream, seq))
        self.assertTrue(pipeline.shutdown(timeout_s=3.0))
        for stream, consumer in consumers.items():
            self.assertFalse(pipeline.worker_stats()[stream].running)
            self.assertTrue(consumer.closed, f"{stream}: consumer.close() was not called")

    def test_shutdown_is_idempotent(self) -> None:
        pipeline = DataPipeline(load_config())
        pipeline.register_consumer("cam1_rgb", RecordingConsumer())
        pipeline.start()
        self.assertTrue(pipeline.shutdown(timeout_s=3.0))
        self.assertTrue(pipeline.shutdown(timeout_s=3.0))

    def test_shutdown_reports_a_worker_that_will_not_join(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        stall = threading.Event()
        pipeline.register_consumer("cam1_rgb", RecordingConsumer(stall_event=stall))
        pipeline.start()
        try:
            pipeline.publish("cam1_rgb", sample("cam1_rgb", 0))
            time.sleep(0.05)   # let the worker enter the stalled consume()
            # The worker is wedged inside consumer code. Shutdown must report
            # that honestly rather than hang or claim a clean stop.
            self.assertFalse(pipeline.shutdown(timeout_s=0.2))
        finally:
            stall.set()

    def test_context_manager_starts_and_shuts_down(self) -> None:
        pipeline = DataPipeline(load_config())
        consumer = RecordingConsumer()
        pipeline.register_consumer("payload_imu", consumer)
        with pipeline:
            pipeline.publish("payload_imu", sample("payload_imu", 0))
        self.assertFalse(pipeline.worker_stats()["payload_imu"].running)

    def test_queued_samples_are_drained_on_clean_shutdown(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        consumer = RecordingConsumer()
        pipeline.register_consumer("payload_imu", consumer)
        pipeline.start()
        for seq in range(30):
            pipeline.publish("payload_imu", sample("payload_imu", seq))
        self.assertTrue(pipeline.shutdown(timeout_s=3.0))
        # Nothing the producer handed over is silently discarded at shutdown.
        self.assertEqual(consumer.sequences, list(range(30)))


class SaturationTests(unittest.TestCase):
    """Concurrent saturation: counters must stay exact and capacity must hold."""

    def test_counters_are_exact_under_concurrent_saturation(self) -> None:
        queue: BoundedSampleQueue[FakeSample] = BoundedSampleQueue("cam1_rgb", 8)
        published = 2000
        consumed: list[int] = []
        stop = threading.Event()

        def drain() -> None:
            while not stop.is_set():
                item = queue.take(0.01)
                if item is not None:
                    consumed.append(item.meta.seq)

        worker = threading.Thread(target=drain)
        worker.start()
        try:
            for seq in range(published):
                queue.publish(sample("cam1_rgb", seq))
        finally:
            time.sleep(0.1)
            stop.set()
            worker.join(2.0)
        stats = queue.stats
        self.assertEqual(stats.published, published)
        # Every published sample was either delivered, dropped, or is still queued.
        self.assertEqual(stats.delivered + stats.dropped_oldest + stats.depth, published)
        self.assertLessEqual(stats.high_water_mark, 8)

    def test_many_producers_and_consumers_do_not_deadlock(self) -> None:
        config = load_config()
        pipeline = DataPipeline(config)
        consumers = {stream: RecordingConsumer(delay_s=0.0005)
                     for stream in ("cam1_rgb", "cam2_mono", "payload_imu", "vehicle_imu")}
        for stream, consumer in consumers.items():
            pipeline.register_consumer(stream, consumer)
        pipeline.start()
        try:
            for seq in range(300):
                for stream in consumers:
                    pipeline.publish(stream, sample(stream, seq))
        finally:
            self.assertTrue(pipeline.shutdown(timeout_s=5.0),
                            "shutdown deadlocked under saturation")


class ConfigValidationTests(unittest.TestCase):
    """Configuration is validated at startup with actionable messages."""

    def setUp(self) -> None:
        import yaml
        with (CONFIG_DIR / "pipeline.yaml").open(encoding="utf-8") as handle:
            self.document = yaml.safe_load(handle)

    def test_repository_config_is_valid(self) -> None:
        config = build_pipeline_config(self.document)
        for stream in REQUIRED_STREAMS:
            self.assertIn(stream, config.queues)

    def test_missing_required_stream_is_rejected(self) -> None:
        document = copy.deepcopy(self.document)
        del document["pipeline"]["queues"]["cam3_mono"]
        with self.assertRaisesRegex(PipelineConfigError, "cam3_mono"):
            build_pipeline_config(document)

    def test_nonpositive_capacity_is_rejected(self) -> None:
        document = copy.deepcopy(self.document)
        document["pipeline"]["queues"]["cam1_rgb"]["capacity"] = 0
        with self.assertRaisesRegex(PipelineConfigError, "positive integer"):
            build_pipeline_config(document)

    def test_unsupported_policy_is_rejected(self) -> None:
        document = copy.deepcopy(self.document)
        document["pipeline"]["queues"]["cam1_rgb"]["policy"] = "block_producer"
        with self.assertRaisesRegex(PipelineConfigError, "not supported"):
            build_pipeline_config(document)

    def test_queued_commands_are_rejected_by_configuration(self) -> None:
        document = copy.deepcopy(self.document)
        document["pipeline"]["commands"]["latest_valid_only"] = False
        with self.assertRaisesRegex(PipelineConfigError, "latest-valid-command-wins"):
            build_pipeline_config(document)

    def test_missing_key_is_an_error_not_a_default(self) -> None:
        document = copy.deepcopy(self.document)
        del document["pipeline"]["workers"]["poll_timeout_s"]
        with self.assertRaisesRegex(PipelineConfigError, "poll_timeout_s"):
            build_pipeline_config(document)


class PipelineWiringTests(unittest.TestCase):
    """Misuse is reported, not silently tolerated."""

    def test_unknown_stream_is_rejected(self) -> None:
        pipeline = DataPipeline(load_config())
        with self.assertRaisesRegex(PipelineError, "unknown stream"):
            pipeline.publish("not_a_stream", sample("x", 0))

    def test_duplicate_consumer_registration_is_rejected(self) -> None:
        pipeline = DataPipeline(load_config())
        pipeline.register_consumer("cam1_rgb", RecordingConsumer())
        with self.assertRaisesRegex(PipelineError, "already registered"):
            pipeline.register_consumer("cam1_rgb", RecordingConsumer())

    def test_registration_after_start_is_rejected(self) -> None:
        pipeline = DataPipeline(load_config())
        pipeline.start()
        try:
            with self.assertRaisesRegex(PipelineError, "after start"):
                pipeline.register_consumer("cam1_rgb", RecordingConsumer())
        finally:
            pipeline.shutdown()

    def test_publish_without_a_consumer_is_allowed_and_bounded(self) -> None:
        # A stream with no consumer must not grow without limit.
        config = load_config()
        pipeline = DataPipeline(config)
        for seq in range(1000):
            pipeline.publish("gimbal_state", sample("gimbal_state", seq))
        capacity = config.queue_for("gimbal_state").capacity
        self.assertEqual(len(pipeline.queue("gimbal_state")), capacity)


if __name__ == "__main__":
    unittest.main()
