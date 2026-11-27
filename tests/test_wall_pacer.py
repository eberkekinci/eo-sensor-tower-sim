'Unit tests for the EO absolute-deadline wall pacer.'

from __future__ import annotations

import statistics
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)

from eo_runtime.wall_pacer import (  # noqa: E402
    NS_PER_MS,
    AbsoluteDeadlinePacer,
    PacerConfig,
    PacerConfigError,
    RunInvalidated,
    load_pacer_config,
)

STEP_NS = 8 * NS_PER_MS


class FakeClock:
    """Deterministic monotonic clock; sleeps advance it with configurable overshoot."""

    def __init__(self, start_ns: int = 1_000, tick_ns: int = 0, sleep_overshoot_ns: int = 0) -> None:
        self.now_ns = start_ns
        self.tick_ns = tick_ns
        self.sleep_overshoot_ns = sleep_overshoot_ns
        self.sleep_requests_ns: list[int] = []

    def read(self) -> int:
        value = self.now_ns
        self.now_ns += self.tick_ns
        return value

    def sleep(self, seconds: float) -> None:
        requested_ns = int(round(seconds * 1_000_000_000))
        self.sleep_requests_ns.append(requested_ns)
        self.now_ns += requested_ns + self.sleep_overshoot_ns

    def stall(self, nanoseconds: int) -> None:
        self.now_ns += nanoseconds


def sleep_only_config(**overrides) -> PacerConfig:
    values = {
        "step_period_ns": STEP_NS,
        "invalidation_threshold_ns": 250 * NS_PER_MS,
        "spin_guard_ns": 0,
        "wait_strategy": "sleep_only",
        "full_catch_up_threshold_ns": 20 * NS_PER_MS,
    }
    values.update(overrides)
    return PacerConfig(**values)


class ConfigValidationTests(unittest.TestCase):
    def test_rejects_spin_guard_at_or_above_step_period(self) -> None:
        with self.assertRaises(PacerConfigError):
            sleep_only_config(spin_guard_ns=STEP_NS, wait_strategy="sleep_then_spin")

    def test_rejects_invalidation_threshold_within_one_step(self) -> None:
        # A single late step is ordinary overshoot, not a large interruption.
        with self.assertRaises(PacerConfigError):
            sleep_only_config(invalidation_threshold_ns=STEP_NS)

    def test_rejects_unknown_wait_strategy(self) -> None:
        with self.assertRaises(PacerConfigError):
            sleep_only_config(wait_strategy="busy_wait")

    def test_project_config_matches_frozen_timing_grid(self) -> None:
        config = load_pacer_config(ROOT)
        self.assertEqual(config.step_period_ns, STEP_NS)
        self.assertGreater(config.invalidation_threshold_ns, config.step_period_ns)
        self.assertLess(config.spin_guard_ns, config.step_period_ns)

    def test_selected_4ms_grid_reuses_the_same_absolute_pacing_policy(self) -> None:
        config = load_pacer_config(ROOT, step_period_ns=4 * NS_PER_MS)
        self.assertEqual(config.step_period_ns, 4 * NS_PER_MS)
        self.assertGreater(config.invalidation_threshold_ns, config.step_period_ns)
        self.assertLess(config.spin_guard_ns, config.step_period_ns)


class DeadlineDerivationTests(unittest.TestCase):
    def test_epoch_is_immutable(self) -> None:
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=FakeClock().read)
        pacer.start(epoch_ns=5_000)
        with self.assertRaises(RuntimeError):
            pacer.start(epoch_ns=9_000)

    def test_deadline_is_always_epoch_plus_index_times_period(self) -> None:
        clock = FakeClock(sleep_overshoot_ns=3 * NS_PER_MS)
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        for index in range(1, 200):
            pacer.wait_for(index)
            # Deadlines never drift with accumulated sleeps, only with the epoch.
            self.assertEqual(pacer.deadline_ns(index), epoch + index * STEP_NS)

    def test_deadline_rejects_negative_index(self) -> None:
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=FakeClock().read)
        pacer.start(epoch_ns=0)
        with self.assertRaises(ValueError):
            pacer.deadline_ns(-1)

    def test_wait_before_start_is_refused(self) -> None:
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=FakeClock().read)
        with self.assertRaises(RuntimeError):
            pacer.wait_for(1)


class DriftCorrectionTests(unittest.TestCase):
    def test_overshoot_shortens_the_next_wait_instead_of_accumulating(self) -> None:
        overshoot = 3 * NS_PER_MS
        clock = FakeClock(sleep_overshoot_ns=overshoot)
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        for index in range(1, 501):
            pacer.wait_for(index)
        # Each sleep after the first is shortened by exactly the prior overshoot.
        self.assertEqual(clock.sleep_requests_ns[0], STEP_NS)
        self.assertTrue(all(value == STEP_NS - overshoot for value in clock.sleep_requests_ns[1:]))
        # Lateness stays bounded at one overshoot rather than growing linearly.
        self.assertEqual(max(pacer.lateness_ns_series), overshoot)
        self.assertEqual(pacer.release_rel_ns_series[-1], 500 * STEP_NS + overshoot)
        self.assertEqual(pacer.shortened_waits, 499)
        self.assertEqual(pacer.zero_wait_releases, 0)

    def test_single_stall_is_absorbed_without_permanent_schedule_shift(self) -> None:
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        for index in range(1, 5):
            pacer.wait_for(index)
        clock.stall(30 * NS_PER_MS)  # below the invalidation threshold
        for index in range(5, 20):
            pacer.wait_for(index)
        # Catch-up is bounded: the 3 deadlines the stall consumed (40, 48, 56 ms)
        # release immediately; the schedule then resumes on the original grid.
        self.assertEqual(pacer.zero_wait_releases, 3)
        self.assertEqual(pacer.release_rel_ns_series[-1], 19 * STEP_NS)
        self.assertEqual(pacer.lateness_ns_series[-1], 0)

    def test_sleep_then_spin_releases_no_earlier_than_the_deadline(self) -> None:
        clock = FakeClock(tick_ns=40_000, sleep_overshoot_ns=-200_000)
        config = sleep_only_config(spin_guard_ns=1 * NS_PER_MS, wait_strategy="sleep_then_spin")
        pacer = AbsoluteDeadlinePacer(config, clock=clock.read, sleep=clock.sleep)
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        for index in range(1, 50):
            release_ns = pacer.wait_for(index)
            self.assertGreaterEqual(release_ns, epoch + index * STEP_NS)
        # The guard keeps the sleep short of the deadline; the spin closes the gap.
        self.assertTrue(all(value <= STEP_NS - config.spin_guard_ns for value in clock.sleep_requests_ns))
        self.assertGreater(sum(pacer._spin_ns), 0)


class RateLimitedCatchUpTests(unittest.TestCase):
    """A capped recovery rate must floor release spacing without reintroducing drift."""

    def test_cap_must_be_below_one_step_period(self) -> None:
        with self.assertRaises(PacerConfigError):
            sleep_only_config(max_catch_up_per_step_ns=STEP_NS)

    def test_rate_limiting_requires_a_full_catch_up_threshold(self) -> None:
        # Without an escape hatch, a large transient accumulates behind the limit and
        # never recovers. This pins the corrected catch-up behavior.
        with self.assertRaises(PacerConfigError):
            sleep_only_config(max_catch_up_per_step_ns=500_000, full_catch_up_threshold_ns=0)

    def test_full_catch_up_threshold_must_be_below_invalidation(self) -> None:
        with self.assertRaises(PacerConfigError):
            sleep_only_config(
                max_catch_up_per_step_ns=500_000,
                full_catch_up_threshold_ns=300 * NS_PER_MS,
            )

    def test_large_transient_escapes_the_rate_limit(self) -> None:
        cap = 2 * NS_PER_MS
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(
            sleep_only_config(max_catch_up_per_step_ns=cap), clock=clock.read, sleep=clock.sleep
        )
        pacer.record_release(0, pacer.start())
        pacer.wait_for(1)
        clock.stall(120 * NS_PER_MS)  # far beyond the 20 ms slew threshold
        for index in range(2, 25):
            pacer.wait_for(index)
        # Both regimes engage in sequence: the bulk of the backlog is consumed at full
        # speed, then the slew regime resumes for the tail once lateness falls under the
        # threshold, and the schedule ends back on the epoch grid.
        self.assertGreater(pacer.full_catch_up_releases, 0)
        self.assertGreater(pacer.rate_limited_releases, 0)
        self.assertEqual(pacer.lateness_ns_series[-1], 0)

    def test_two_ms_cap_recovers_faster_than_the_camera_injection(self) -> None:
        # Recovery is one cap per step whenever the pacer is behind; the measured
        # camera-step injection is ~1.1 ms per five steps, so lateness cannot accumulate.
        cap = 2 * NS_PER_MS
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(
            sleep_only_config(max_catch_up_per_step_ns=cap), clock=clock.read, sleep=clock.sleep
        )
        pacer.record_release(0, pacer.start())
        for period in range(40):
            for offset in range(5):
                index = period * 5 + offset + 1
                if offset == 0:
                    clock.stall(1_100_000)  # camera-step overrun
                pacer.wait_for(index)
        self.assertLessEqual(max(pacer.lateness_ns_series), 1_100_000)
        self.assertEqual(pacer.full_catch_up_releases, 0)

    def test_overrun_is_slewed_instead_of_bunched(self) -> None:
        cap = 500_000
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(
            sleep_only_config(max_catch_up_per_step_ns=cap), clock=clock.read, sleep=clock.sleep
        )
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        for index in range(1, 5):
            pacer.wait_for(index)
        clock.stall(10 * NS_PER_MS)  # overrun that puts the pacer past its next deadline
        releases = [pacer.wait_for(index) for index in range(5, 25)]
        spacing = [releases[i + 1] - releases[i] for i in range(len(releases) - 1)]
        # This is the guarantee that removes the bunching: no release is ever issued
        # closer to its predecessor than one period minus the cap.
        self.assertGreaterEqual(min(spacing), STEP_NS - cap)
        self.assertGreater(pacer.rate_limited_releases, 0)

    def test_schedule_returns_to_the_absolute_grid_after_slewing(self) -> None:
        cap = 500_000
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(
            sleep_only_config(max_catch_up_per_step_ns=cap), clock=clock.read, sleep=clock.sleep
        )
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        pacer.wait_for(1)
        clock.stall(10 * NS_PER_MS)
        for index in range(2, 40):
            pacer.wait_for(index)
        # Recovery is gradual, then exact: lateness returns to zero on the epoch grid.
        self.assertEqual(pacer.lateness_ns_series[-1], 0)
        self.assertEqual(pacer.release_rel_ns_series[-1], 39 * STEP_NS)

    def test_uncapped_default_still_recovers_in_one_step(self) -> None:
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        pacer.record_release(0, pacer.start())
        pacer.wait_for(1)
        clock.stall(10 * NS_PER_MS)
        pacer.wait_for(2)
        # Uncapped, the whole overrun is taken on the next step -- the bunching case.
        self.assertEqual(pacer.zero_wait_releases, 1)
        self.assertEqual(pacer.rate_limited_releases, 0)


class InvalidationTests(unittest.TestCase):
    def test_large_interruption_invalidates_instead_of_bursting(self) -> None:
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        pacer.wait_for(1)
        clock.stall(400 * NS_PER_MS)  # simulated suspend / debugger pause
        with self.assertRaises(RunInvalidated) as raised:
            pacer.wait_for(2)
        self.assertEqual(raised.exception.step_index, 2)
        self.assertGreater(raised.exception.lateness_ns, 250 * NS_PER_MS)
        self.assertIsNotNone(pacer.invalidation)
        self.assertEqual(pacer.summary()["invalidated"], 1)
        self.assertEqual(pacer.summary()["invalidated_at_step"], 2)
        # No catch-up burst: the run stops at the offending step.
        self.assertEqual(pacer.released_steps, 3)

    def test_stall_just_below_threshold_does_not_invalidate(self) -> None:
        clock = FakeClock()
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        clock.stall(200 * NS_PER_MS)
        pacer.wait_for(1)
        self.assertIsNone(pacer.invalidation)


class InterruptionRecoveryTests(unittest.TestCase):
    """A short interruption invalidates the run but does not stop pacing."""

    def recovering_pacer(self, clock: FakeClock, limit: int = 5, window_s: float = 60):
        config = sleep_only_config(interruption_recovery_limit=limit,
                                   interruption_recovery_window_ns=int(window_s * 1e9))
        pacer = AbsoluteDeadlinePacer(config, clock=clock.read, sleep=clock.sleep)
        pacer.record_release(0, pacer.start())
        return pacer

    def test_short_interruption_invalidates_then_resumes_without_a_burst(self) -> None:
        clock = FakeClock()
        pacer = self.recovering_pacer(clock)
        pacer.wait_for(1)
        clock.stall(400 * NS_PER_MS)
        late_release = pacer.wait_for(2)  # recovers instead of raising
        self.assertEqual(pacer.summary()["invalidated"], 1)
        self.assertEqual(pacer.summary()["invalidated_at_step"], 2)
        self.assertEqual((pacer.summary()["interruptions"],
                          pacer.summary()["interruption_recoveries"]), (1, 1))
        # The schedule re-anchors at the late release: the next step waits one full
        # period instead of being released immediately to catch up.
        releases = [pacer.wait_for(step) for step in range(3, 8)]
        self.assertEqual(releases[0] - late_release, STEP_NS)
        self.assertEqual([b - a for a, b in zip(releases, releases[1:])], [STEP_NS] * 4)
        self.assertEqual(list(pacer.lateness_ns_series[-5:]), [0] * 5)
        # Instrumentation stays relative to the original start and shows the shift.
        offsets = list(pacer.release_rel_ns_series)
        self.assertEqual(offsets, sorted(offsets))
        self.assertGreater(offsets[2] - 2 * STEP_NS, 250 * NS_PER_MS)

    def test_more_than_the_limit_within_the_window_stops(self) -> None:
        clock = FakeClock()
        pacer = self.recovering_pacer(clock, limit=5, window_s=60)
        step = 0
        for _ in range(5):
            step += 1
            clock.stall(300 * NS_PER_MS)
            pacer.wait_for(step)
        self.assertEqual(pacer.recoveries, 5)
        step += 1
        clock.stall(300 * NS_PER_MS)
        with self.assertRaises(RunInvalidated) as raised:
            pacer.wait_for(step)
        self.assertEqual(raised.exception.step_index, step)
        self.assertEqual((pacer.summary()["interruptions"], pacer.recoveries), (6, 5))
        # The first interruption stays the recorded invalidation.
        self.assertEqual(pacer.invalidation["step_index"], 1)

    def test_interruptions_spread_beyond_the_window_keep_recovering(self) -> None:
        clock = FakeClock()
        pacer = self.recovering_pacer(clock, limit=2, window_s=60)
        step = 0
        for _ in range(6):
            step += 1
            clock.stall(61 * 1_000_000_000)  # one long interruption per minute
            pacer.wait_for(step)
        self.assertEqual(pacer.recoveries, 6)

    def test_zero_limit_keeps_stop_on_first_interruption(self) -> None:
        clock = FakeClock()
        pacer = self.recovering_pacer(clock, limit=0, window_s=0)
        clock.stall(400 * NS_PER_MS)
        with self.assertRaises(RunInvalidated):
            pacer.wait_for(1)
        self.assertEqual(pacer.recoveries, 0)

    def test_recovery_settings_are_validated(self) -> None:
        with self.assertRaises(PacerConfigError):
            sleep_only_config(interruption_recovery_limit=-1)
        with self.assertRaises(PacerConfigError):
            sleep_only_config(interruption_recovery_limit=3, interruption_recovery_window_ns=0)
        with self.assertRaises(PacerConfigError):
            sleep_only_config(interruption_recovery_limit=True,
                              interruption_recovery_window_ns=NS_PER_MS)

    def test_project_configuration_enables_recovery(self) -> None:
        config = load_pacer_config(ROOT)
        self.assertEqual(config.interruption_recovery_limit, 5)
        self.assertEqual(config.interruption_recovery_window_ns, 60 * 1_000_000_000)


class RealClockTests(unittest.TestCase):
    """Two seconds of genuine monotonic pacing before any Webots run."""

    def test_real_monotonic_pacing_holds_the_schedule(self) -> None:
        config = PacerConfig(
            step_period_ns=STEP_NS,
            invalidation_threshold_ns=250 * NS_PER_MS,
            spin_guard_ns=1 * NS_PER_MS,
            wait_strategy="sleep_then_spin",
        )
        pacer = AbsoluteDeadlinePacer(config)
        steps = 250
        epoch = pacer.start()
        pacer.record_release(0, epoch)
        for index in range(1, steps + 1):
            pacer.wait_for(index)
        lateness_ms = [value / NS_PER_MS for value in pacer.lateness_ns_series]
        final_offset_ms = (pacer.release_rel_ns_series[-1] - steps * STEP_NS) / NS_PER_MS
        self.assertGreaterEqual(min(lateness_ms), 0.0)
        self.assertLess(final_offset_ms, 2.0, f"endpoint drift {final_offset_ms:.3f} ms")
        self.assertLess(statistics.median(lateness_ms), 1.0)
        self.assertIsNone(pacer.invalidation)

    def test_write_csv_emits_one_row_per_release(self) -> None:
        import csv
        import tempfile

        clock = FakeClock(sleep_overshoot_ns=1 * NS_PER_MS)
        pacer = AbsoluteDeadlinePacer(sleep_only_config(), clock=clock.read, sleep=clock.sleep)
        pacer.record_release(0, pacer.start())
        for index in range(1, 10):
            pacer.wait_for(index)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "pacing.csv"
            pacer.write_csv(path)
            with path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
        self.assertEqual(len(rows), 10)
        self.assertEqual([int(row["step_index"]) for row in rows], list(range(10)))
        self.assertEqual(float(rows[-1]["deadline_rel_s"]), 9 * STEP_NS / 1e9)


if __name__ == "__main__":
    unittest.main()
