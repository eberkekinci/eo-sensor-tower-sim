"""Final network-send spacing cannot be bypassed by worker catch-up."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_pipeline.paced_consumer import PacedConsumer  # noqa: E402


class FakeClock:
    def __init__(self) -> None:
        self.now_ns = 0

    def now(self) -> int:
        return self.now_ns

    def sleep(self, seconds: float) -> None:
        self.now_ns += round(seconds * 1_000_000_000)


class Recorder:
    def __init__(self, clock: FakeClock) -> None:
        self.clock = clock
        self.started_ns: list[int] = []
        self.opened = False
        self.closed = False

    def open(self) -> None:
        self.opened = True

    def consume(self, sample: object) -> None:
        self.started_ns.append(self.clock.now())
        self.clock.now_ns += 100_000

    def close(self) -> None:
        self.closed = True


class PacedConsumerTests(unittest.TestCase):
    def test_backlogged_samples_stay_spaced_after_previous_send_finishes(self) -> None:
        clock = FakeClock()
        recorder = Recorder(clock)
        consumer = PacedConsumer(recorder, 7_000_000, clock.now, clock.sleep)
        consumer.open()
        for index in range(5):
            consumer.consume(index)
        consumer.close()
        self.assertTrue(recorder.opened and recorder.closed)
        self.assertEqual([b - a for a, b in zip(recorder.started_ns,
                                                   recorder.started_ns[1:])],
                         [7_100_000] * 4)

    def test_normal_eight_millisecond_source_keeps_its_cadence(self) -> None:
        clock = FakeClock()
        recorder = Recorder(clock)
        consumer = PacedConsumer(recorder, 7_000_000, clock.now, clock.sleep)
        consumer.consume(0)
        clock.now_ns = 8_000_000
        consumer.consume(1)
        self.assertEqual(recorder.started_ns, [0, 8_000_000])


if __name__ == "__main__":
    unittest.main()
