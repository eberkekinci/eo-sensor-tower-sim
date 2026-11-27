'Unit evidence for the EO paced output emitter.'

from __future__ import annotations

import sys
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_runtime.host import monotonic_ns as host_monotonic_ns  # noqa: E402
from eo_pipeline.emitter import (  # noqa: E402
    STACKED_PAIR_SHORT_FRACTION,
    EmitterConfig,
    EmitterConfigError,
    PacedEmitter,
    build_emitter_config,
    load_emitter_config,
)

NS_PER_MS = 1_000_000
PERIOD_NS = 8 * NS_PER_MS
FLOOR_NS = 6 * NS_PER_MS


def make_config(**overrides) -> EmitterConfig:
    settings = dict(
        enabled=True,
        step_period_ns=PERIOD_NS,
        latency_steps=1,
        min_spacing_ns=FLOOR_NS,
        sender_spacing_fraction=0.875,
        max_pending_batches=64,
        wait_strategy="sleep_only",
        invalidation_threshold_ns=250 * NS_PER_MS,
    )
    settings.update(overrides)
    return EmitterConfig(**settings)


def stacked_pairs(intervals_ms: list[float], nominal_ms: float = 8.0) -> int:
    """The analyzer's definition: >1.25x nominal immediately followed by <0.75x."""
    return sum(
        1
        for a, b in zip(intervals_ms, intervals_ms[1:])
        if a > 1.25 * nominal_ms and b < STACKED_PAIR_SHORT_FRACTION * nominal_ms
    )


class ReleaseRecorder:
    """Collects release instants off the emitter thread without doing I/O."""

    def __init__(self) -> None:
        self.releases: list[tuple[int, int]] = []
        self._lock = threading.Lock()

    def __call__(self, index: int, batch: list, release_ns: int) -> None:
        with self._lock:
            self.releases.append((index, release_ns))

    @property
    def intervals_ms(self) -> list[float]:
        stamps = [ns for _, ns in self.releases]
        return [(b - a) / NS_PER_MS for a, b in zip(stamps, stamps[1:])]


class EmitterConfigValidation(unittest.TestCase):
    def test_latency_steps_below_one_is_rejected(self) -> None:
        with self.assertRaises(EmitterConfigError):
            make_config(latency_steps=0)

    def test_floor_at_or_above_the_period_is_rejected(self) -> None:
        # A floor that cannot be drained would convert a transient into unbounded lag.
        with self.assertRaises(EmitterConfigError):
            make_config(min_spacing_ns=PERIOD_NS)

    def test_floor_yields_the_matching_pacer_catch_up_allowance(self) -> None:
        self.assertEqual(make_config().max_catch_up_per_step_ns, 2 * NS_PER_MS)

    def test_pacer_never_spins_because_the_gil_is_shared(self) -> None:
        pacer_config = make_config().pacer_config()
        self.assertEqual(pacer_config.wait_strategy, "sleep_only")
        self.assertEqual(pacer_config.spin_guard_ns, 0)

    def test_missing_key_is_an_error_not_a_default(self) -> None:
        with self.assertRaises(EmitterConfigError) as caught:
            build_emitter_config({"pipeline": {"emitter": {"enabled": True}}}, PERIOD_NS)
        self.assertIn("missing required keys", str(caught.exception))

    def test_project_configuration_loads_and_floors_at_the_stacked_pair_boundary(self) -> None:
        config = load_emitter_config(ROOT, PERIOD_NS)
        self.assertEqual(
            config.min_spacing_ns,
            int(STACKED_PAIR_SHORT_FRACTION * config.step_period_ns),
            "the shipped floor must sit exactly on the analyzer's short-interval "
            "boundary; that is what makes a stacked pair unconstructible",
        )

    def test_selected_4ms_grid_uses_a_3ms_profile_floor(self) -> None:
        config = load_emitter_config(
            ROOT,
            4 * NS_PER_MS,
            latency_steps=1,
            min_spacing_ms=3.0,
        )
        self.assertEqual(config.step_period_ns, 4 * NS_PER_MS)
        self.assertEqual(config.min_spacing_ns, 3 * NS_PER_MS)
        self.assertEqual(config.max_catch_up_per_step_ns, 1 * NS_PER_MS)


class EmitterReleaseSpacing(unittest.TestCase):
    """The structural guarantee, driven by the measured stall pattern."""

    STEPS = 150  # 1.2 s at 8 ms; 30 render-stall steps

    #: The controller's loop counter is already well past zero when the measurement
    #: epoch is taken, because the warm-up runs first (5 s / 8 ms = 625 steps). Every
    #: spacing test therefore runs at a realistic nonzero epoch step index.
    EPOCH_STEP = 625

    def _run_pattern(self, late_ms: float, every: int = 5,
                     epoch_step: int | None = None) -> ReleaseRecorder:
        first = self.EPOCH_STEP if epoch_step is None else epoch_step
        recorder = ReleaseRecorder()
        emitter = PacedEmitter(make_config(), recorder)
        # The emitter's own clock: QPC on Windows, where time.monotonic is a
        # different, 15.6 ms clock with its own origin.
        epoch_ns = host_monotonic_ns()
        emitter.start(epoch_ns, epoch_step_index=first)
        try:
            for offset in range(self.STEPS):
                index = first + offset
                # Submit when the simulation loop would actually have the sample:
                # on its deadline plus the step's own duration.
                delay_ns = int((late_ms if offset % every == 0 else 0.3) * NS_PER_MS)
                target_ns = epoch_ns + offset * PERIOD_NS + delay_ns
                remaining = target_ns - host_monotonic_ns()
                if remaining > 0:
                    time.sleep(remaining / 1_000_000_000.0)
                emitter.submit(index, [f"sample-{index}"])
        finally:
            self.assertTrue(emitter.stop(timeout_s=5.0), "emitter thread did not join")
        self.assertEqual(emitter.stats.dropped_batches, 0)
        return recorder

    def test_measured_render_stall_produces_no_short_interval(self) -> None:
        # 8.09 ms step blocking, the measured value with shadows and AA enabled.
        recorder = self._run_pattern(late_ms=8.09)
        intervals = recorder.intervals_ms
        self.assertGreater(len(intervals), 100)
        self.assertGreaterEqual(
            min(intervals), 6.0,
            f"release floor breached; min interval was {min(intervals):.3f} ms",
        )

    def test_measured_render_stall_produces_no_stacked_pair(self) -> None:
        recorder = self._run_pattern(late_ms=8.09)
        self.assertEqual(stacked_pairs(recorder.intervals_ms), 0)

    def test_worst_case_lateness_still_cannot_stack(self) -> None:
        # 19.7 ms is the measured maximum sample lateness over a 120 s paced run,
        # far beyond the 8 ms latency budget. The floor must still hold.
        recorder = self._run_pattern(late_ms=19.7, every=5)
        intervals = recorder.intervals_ms
        self.assertGreaterEqual(min(intervals), 6.0)
        self.assertEqual(stacked_pairs(intervals), 0)

    def test_backlog_drains_and_every_sample_is_released(self) -> None:
        recorder = self._run_pattern(late_ms=19.7, every=5)
        self.assertEqual(len(recorder.releases), self.STEPS)
        self.assertEqual(
            [i for i, _ in recorder.releases],
            list(range(self.EPOCH_STEP, self.EPOCH_STEP + self.STEPS)),
        )

    def test_nonzero_epoch_step_does_not_shift_the_grid(self) -> None:
        """Regression: deadlines are relative to the epoch STEP, not to index 0.

        Computing them from the absolute index put the whole grid
        `epoch_step_index` periods in the future, so the emitter waited on batches
        the bounded buffer had already evicted and released nothing at all.
        """
        recorder = self._run_pattern(late_ms=8.09, epoch_step=625)
        self.assertEqual(len(recorder.releases), self.STEPS)
        median = sorted(recorder.intervals_ms)[len(recorder.intervals_ms) // 2]
        self.assertAlmostEqual(
            median, 8.0, delta=0.5,
            msg=f"release grid is not the 8 ms period; median interval {median:.3f} ms",
        )

    def test_release_grid_is_identical_from_a_zero_epoch_step(self) -> None:
        at_zero = self._run_pattern(late_ms=8.09, epoch_step=0).intervals_ms
        at_625 = self._run_pattern(late_ms=8.09, epoch_step=625).intervals_ms
        self.assertEqual(len(at_zero), len(at_625))
        self.assertEqual(stacked_pairs(at_zero), stacked_pairs(at_625))
        self.assertGreaterEqual(min(at_zero), 6.0)
        self.assertGreaterEqual(min(at_625), 6.0)


class EmitterInterruptionRecovery(unittest.TestCase):
    """A stalled simulation invalidates the run, but output resumes afterwards."""

    EPOCH_STEP = 625

    def _run_with_stall(self, config: EmitterConfig, stall_after: int = 20,
                        stall_ms: float = 300, steps: int = 60):
        recorder = ReleaseRecorder()
        emitter = PacedEmitter(config, recorder)
        epoch_ns = host_monotonic_ns()
        emitter.start(epoch_ns, epoch_step_index=self.EPOCH_STEP)
        submit_ns: dict[int, int] = {}
        shift_ns = 0
        try:
            for offset in range(steps):
                if offset == stall_after:
                    shift_ns = int(stall_ms * NS_PER_MS)  # the loop produces nothing meanwhile
                target_ns = epoch_ns + offset * PERIOD_NS + shift_ns + int(0.3 * NS_PER_MS)
                remaining = target_ns - host_monotonic_ns()
                if remaining > 0:
                    time.sleep(remaining / 1_000_000_000.0)
                index = self.EPOCH_STEP + offset
                submit_ns[index] = host_monotonic_ns()
                emitter.submit(index, [index])
        finally:
            self.assertTrue(emitter.stop(timeout_s=5.0), "emitter thread did not join")
        return emitter, recorder, submit_ns

    def test_output_resumes_after_a_short_stall_without_a_burst(self) -> None:
        config = make_config(interruption_recovery_limit=5,
                             interruption_recovery_window_ns=60 * 1_000_000_000)
        emitter, recorder, submit_ns = self._run_with_stall(config)
        self.assertTrue(emitter.stats.invalidated)
        self.assertEqual(emitter.stats.recoveries, 1)
        self.assertFalse(emitter.stats.gave_up)
        self.assertEqual(emitter.stats.dropped_batches, 0)
        released = [index for index, _ in recorder.releases]
        last = self.EPOCH_STEP + 59
        self.assertIn(last, released, "output must keep flowing after the stall")
        self.assertGreaterEqual(min(recorder.intervals_ms), FLOOR_NS / NS_PER_MS)
        # After recovery the hand-off latency is back to about one step, not the stall.
        tail = [ns - submit_ns[index] for index, ns in recorder.releases[-10:]]
        self.assertLess(max(tail) / NS_PER_MS, 3 * PERIOD_NS / NS_PER_MS)

    def test_without_allowance_the_emitter_stops_as_before(self) -> None:
        emitter, recorder, _ = self._run_with_stall(make_config())
        self.assertTrue(emitter.stats.invalidated)
        self.assertTrue(emitter.stats.gave_up)
        self.assertEqual(emitter.stats.recoveries, 0)
        self.assertNotIn(self.EPOCH_STEP + 59, [index for index, _ in recorder.releases])

    def test_recovery_discards_a_stale_backlog_and_resumes_with_the_newest(self) -> None:
        # Deterministic: no release thread; drive the recovery path directly.
        config = make_config(interruption_recovery_limit=5,
                             interruption_recovery_window_ns=60 * 1_000_000_000)
        emitter = PacedEmitter(config, ReleaseRecorder())
        emitter._pacer.start(1_000_000)
        for index in range(10):
            emitter.submit(index, [index])
        emitter._pacer.recoveries = 1  # as if wait_for just re-anchored at index 2
        release_ns = 900 * NS_PER_MS
        self.assertEqual(emitter._recover(2, release_ns), 9)
        self.assertEqual(emitter.stats.recovery_discarded_batches, 9)
        self.assertEqual(list(emitter._pending), [9])
        self.assertEqual(emitter._pacer.deadline_ns(emitter._pacer_index(9)), release_ns)
        self.assertEqual((emitter.stats.recoveries, emitter.stats.invalidated), (1, True))
        self.assertEqual(emitter.stats.dropped_batches, 0)

    def test_project_configuration_enables_recovery(self) -> None:
        config = load_emitter_config(ROOT, PERIOD_NS)
        self.assertEqual(config.interruption_recovery_limit, 5)
        self.assertEqual(config.pacer_config().interruption_recovery_window_ns, 60 * 1_000_000_000)


class EmitterBounding(unittest.TestCase):
    def test_buffer_is_bounded_and_drops_are_counted(self) -> None:
        # No emitter thread is started, so nothing drains: the buffer must bound
        # itself rather than grow without limit.
        emitter = PacedEmitter(make_config(max_pending_batches=4), ReleaseRecorder())
        for index in range(20):
            emitter.submit(index, [index])
        self.assertEqual(emitter.stats.dropped_batches, 16)
        self.assertEqual(emitter.stats.max_pending_depth, 4)


if __name__ == "__main__":
    unittest.main()
