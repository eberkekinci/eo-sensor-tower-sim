'Paced output emitter: release buffered samples on absolute wall deadlines.'

from __future__ import annotations

import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Final, Mapping


# and three scored gate runs. It lives beside the Supervisor controller that owns
# it and is imported here the same way `tests/test_wall_pacer.py` imports it,
# rather than being reimplemented. If a third consumer appears it should move to a

from eo_runtime.wall_pacer import (  # noqa: E402
    NS_PER_MS,
    NS_PER_S,
    AbsoluteDeadlinePacer,
    PacerConfig,
    RunInvalidated,
    recovery_limit,
)

#: Nominal-interval fraction below which the analyzer scores an interval as the
#: short half of a stacked pair. Flooring spacing at exactly this fraction is what
#: makes the stacked-pair criterion unreachable by construction.
STACKED_PAIR_SHORT_FRACTION: Final = 0.75

EVENT_EMITTER_LATE: Final = "emitter_release_late"
EVENT_EMITTER_DROP: Final = "emitter_batch_dropped"


class EmitterConfigError(ValueError):
    """Raised when the configured emitter parameters are unusable."""


@dataclass(frozen=True)
class EmitterConfig:
    """Project-owned emitter parameters (`config/pipeline.yaml`)."""

    enabled: bool
    step_period_ns: int
    latency_steps: int
    min_spacing_ns: int
    sender_spacing_fraction: float
    max_pending_batches: int
    wait_strategy: str
    invalidation_threshold_ns: int
    interruption_recovery_limit: int = 0
    interruption_recovery_window_ns: int = 0

    def __post_init__(self) -> None:
        if self.step_period_ns <= 0:
            raise EmitterConfigError("emitter.step_period_ns must be positive.")
        if self.latency_steps < 1:
            raise EmitterConfigError(
                "emitter.latency_steps must be at least 1: a sample cannot be released "
                "on the same grid instant the step that produces it is released."
            )
        if not 0 < self.min_spacing_ns < self.step_period_ns:
            raise EmitterConfigError(
                "emitter.min_spacing_ns must be positive and smaller than step_period_ns; "
                "a floor at or above the period could never be drained."
            )
        if not (self.min_spacing_ns / self.step_period_ns <=
                self.sender_spacing_fraction < 1.0):
            raise EmitterConfigError(
                "emitter.sender_spacing_fraction must be at least the emitter floor "
                "fraction and below 1.0.")
        if self.max_pending_batches < 1:
            raise EmitterConfigError("emitter.max_pending_batches must be at least 1.")

    @property
    def sender_min_spacing_ns(self) -> int:
        """Additional floor at the final network consumer send boundary."""
        return int(round(self.step_period_ns * self.sender_spacing_fraction))

    @property
    def max_catch_up_per_step_ns(self) -> int:
        """Recovery allowance that yields exactly `min_spacing_ns` of release floor."""
        return self.step_period_ns - self.min_spacing_ns

    def pacer_config(self) -> PacerConfig:
        return PacerConfig(
            step_period_ns=self.step_period_ns,
            invalidation_threshold_ns=self.invalidation_threshold_ns,
            spin_guard_ns=0,
            wait_strategy=self.wait_strategy,
            max_catch_up_per_step_ns=self.max_catch_up_per_step_ns,
            # Full catch-up must stay below invalidation but above any lateness the
            # floor is meant to slew, so an ordinary render stall is spread while a
            # genuine interruption is not absorbed silently.
            full_catch_up_threshold_ns=self.invalidation_threshold_ns // 2,
            interruption_recovery_limit=self.interruption_recovery_limit,
            interruption_recovery_window_ns=self.interruption_recovery_window_ns,
        )


@dataclass
class EmitterStats:
    """Counters for one emitter run."""

    released_batches: int = 0
    released_samples: int = 0
    late_releases: int = 0
    starved_releases: int = 0
    dropped_batches: int = 0
    max_pending_depth: int = 0
    max_release_lateness_ns: int = 0
    max_starvation_wait_ns: int = 0
    # Set by the first interruption and never cleared, even after recovery.
    invalidated: bool = False
    recoveries: int = 0
    recovery_discarded_batches: int = 0
    # The recovery allowance ran out and the release thread stopped.
    gave_up: bool = False

    def summary(self) -> str:
        return (
            f"emitter: batches={self.released_batches} samples={self.released_samples} "
            f"late={self.late_releases} starved={self.starved_releases} "
            f"dropped={self.dropped_batches} max_depth={self.max_pending_depth} "
            f"recoveries={self.recoveries} "
            f"recovery_discarded={self.recovery_discarded_batches} "
            f"max_lateness_ms={self.max_release_lateness_ns / NS_PER_MS:.6f} "
            f"max_starvation_ms={self.max_starvation_wait_ns / NS_PER_MS:.6f}"
        )


class PacedEmitter:
    """Release buffered per-step sample batches on an absolute wall-deadline grid.

    The simulation loop calls `submit()` and nothing else. One thread releases
    batch `k` no earlier than `epoch_ns + (k + latency_steps) * step_period_ns`
    and never closer than `min_spacing_ns` to the previous *actual* release.

    On the two waits. The absolute grid comes from `AbsoluteDeadlinePacer`, so
    ordinary overshoot shortens the next wait instead of accumulating drift. The
    spacing floor is then applied a second time against the measured previous
    release, because a batch that is not yet buffered when its deadline arrives
    makes the pacer's own release timestamp earlier than the truth. Enforcing the
    floor against the real instant is what turns "stacked pairs are unlikely" into
    "stacked pairs are unconstructible".
    """

    def __init__(
        self,
        config: EmitterConfig,
        emit: Callable[[int, list[Any], int], None],
        clock: Callable[[], int] | None = None,
        sleep: Callable[[float], None] | None = None,
    ) -> None:
        import time

        self.config = config
        self._emit = emit
        from eo_runtime.host import monotonic_ns as host_monotonic_ns

        self._clock = clock or host_monotonic_ns
        self._sleep = sleep or time.sleep
        self._pacer = AbsoluteDeadlinePacer(
            config.pacer_config(), clock=self._clock, sleep=self._sleep
        )
        self.stats = EmitterStats()
        self._pending: dict[int, list[Any]] = {}
        self._condition = threading.Condition(threading.Lock())
        self._stopping = False
        self._producer_index = -1
        # Step indices come from the controller's own loop counter, which is already
        # well past zero when the measurement epoch is taken (the warm-up runs first).
        # Deadlines are relative to the epoch STEP, not to absolute index 0; without
        # this the whole grid sits `epoch_step_index` periods in the future and the
        # emitter waits for batches the bounded buffer has already evicted.
        self._epoch_step_index = 0
        self._last_release_ns: int | None = None
        self._thread: threading.Thread | None = None
        self._error: BaseException | None = None

    # -- producer side (simulation loop) ------------------------------------
    def start(self, epoch_ns: int, epoch_step_index: int = 0) -> None:
        """Fix the immutable epoch and start the release thread.

        `epoch_step_index` is the producer's step index at `epoch_ns`. Release
        deadlines are `epoch_ns + (index - epoch_step_index + latency_steps) *
        step_period_ns`, so a producer whose counter does not start at zero is
        still scheduled on the grid that actually begins at the epoch.
        """
        if self._thread is not None:
            raise RuntimeError("emitter already started.")
        if epoch_step_index < 0:
            raise ValueError("epoch_step_index must not be negative.")
        self._epoch_step_index = epoch_step_index
        self._pacer.start(epoch_ns)
        self._thread = threading.Thread(target=self._run, name="paced-emitter", daemon=True)
        self._thread.start()

    def submit(self, step_index: int, samples: list[Any]) -> bool:
        """Buffer one step's samples. Constant time; never waits on the emitter.

        Returns False if buffering this batch evicted an older one.
        """
        evicted = False
        with self._condition:
            self._pending[step_index] = samples
            self._producer_index = max(self._producer_index, step_index)
            while len(self._pending) > self.config.max_pending_batches:
                oldest = min(self._pending)
                del self._pending[oldest]
                self.stats.dropped_batches += 1
                evicted = True
            depth = len(self._pending)
            if depth > self.stats.max_pending_depth:
                self.stats.max_pending_depth = depth
            self._condition.notify()
        return not evicted

    # -- release thread ------------------------------------------------------
    def _pacer_index(self, index: int) -> int:
        """Grid position of batch `index`, measured from the epoch step."""
        return index - self._epoch_step_index + self.config.latency_steps

    def _run(self) -> None:
        try:
            index = self._epoch_step_index
            while True:
                with self._condition:
                    if self._stopping and not self._pending:
                        return
                    # Skip indices the bounded buffer already evicted, so a stalled
                    # emitter resynchronises instead of waiting for a batch that no
                    # longer exists.
                    if self._pending and index < min(self._pending):
                        index = min(self._pending)
                try:
                    release_ns = self._pacer.wait_for(self._pacer_index(index))
                except RunInvalidated:
                    self.stats.invalidated = True
                    self.stats.gave_up = True
                    return
                if self._pacer.recoveries > self.stats.recoveries:
                    index = self._recover(index, release_ns)
                batch = self._await_batch(index)
                if batch is None:
                    if self._stopping:
                        return
                    index += 1
                    continue
                release_ns = self._enforce_spacing(release_ns)
                deadline_ns = self._pacer.deadline_ns(self._pacer_index(index))
                lateness_ns = release_ns - deadline_ns
                if lateness_ns > 0:
                    self.stats.late_releases += 1
                    self.stats.max_release_lateness_ns = max(
                        self.stats.max_release_lateness_ns, lateness_ns
                    )
                self._emit(index, batch, release_ns)
                self.stats.released_batches += 1
                self.stats.released_samples += len(batch)
                self._last_release_ns = release_ns
                index += 1
        except BaseException as error:
            self._error = error

    def _recover(self, index: int, release_ns: int) -> int:
        """After an interruption, resume with the newest buffered batch.

        Older buffered batches are stale and discarded (counted), so the output
        neither bursts nor carries the backlog as permanent latency.
        """
        self.stats.invalidated = True
        self.stats.recoveries = self._pacer.recoveries
        with self._condition:
            if not self._pending:
                return index
            newest = max(self._pending)
            for stale in [item for item in self._pending if item < newest]:
                del self._pending[stale]
                self.stats.recovery_discarded_batches += 1
        if newest > index:
            self._pacer.reanchor(self._pacer_index(newest), release_ns)
            return newest
        return index

    def _await_batch(self, index: int) -> list[Any] | None:
        """Take batch `index`, waiting if the producer has not reached it yet."""
        started_ns = self._clock()
        starved = False
        with self._condition:
            while index not in self._pending:
                if self._stopping:
                    return None
                # The producer has moved past this index without ever submitting it,
                # so it will never arrive.
                if self._producer_index > index:
                    return None
                starved = True
                self._condition.wait(self.config.step_period_ns / 1_000_000_000.0)
            batch = self._pending.pop(index)
        if starved:
            self.stats.starved_releases += 1
            self.stats.max_starvation_wait_ns = max(
                self.stats.max_starvation_wait_ns, self._clock() - started_ns
            )
        return batch

    def _enforce_spacing(self, release_ns: int) -> int:
        """Hold until `min_spacing_ns` has elapsed since the previous actual release."""
        if self._last_release_ns is None:
            return release_ns
        earliest_ns = self._last_release_ns + self.config.min_spacing_ns
        now_ns = self._clock()
        if now_ns < earliest_ns:
            self._sleep((earliest_ns - now_ns) / 1_000_000_000.0)
            now_ns = self._clock()
        return max(now_ns, release_ns)

    # -- shutdown ------------------------------------------------------------
    def stop(self, timeout_s: float = 2.0) -> bool:
        """Stop the release thread once the buffer has drained. Idempotent."""
        if self._thread is None:
            return True
        with self._condition:
            self._stopping = True
            self._condition.notify_all()
        self._thread.join(timeout_s)
        joined = not self._thread.is_alive()
        self._thread = None
        if self._error is not None:
            raise self._error
        return joined

    @property
    def pacer(self) -> AbsoluteDeadlinePacer:
        """The underlying deadline pacer, for instrumentation and tests."""
        return self._pacer


def build_emitter_config(
    document: Mapping[str, Any], step_period_ns: int
) -> EmitterConfig:
    'Validate `pipeline.emitter`, failing with actionable messages (docs/reference/requirements.md).'
    try:
        section = document["pipeline"]["emitter"]
    except (KeyError, TypeError) as error:
        raise EmitterConfigError(
            "config/pipeline.yaml must define pipeline.emitter; a missing key is an "
            "error, never a silent default."
        ) from error
    if not isinstance(section, Mapping):
        raise EmitterConfigError("pipeline.emitter must be a mapping.")
    required = ("enabled", "latency_steps", "min_spacing_ms", "sender_spacing_fraction", "max_pending_batches",
                "wait_strategy", "large_overrun_invalidation_ms", "interruption_recovery_limit",
                "interruption_recovery_window_s")
    missing = [key for key in required if section.get(key) is None]
    if missing:
        raise EmitterConfigError(
            f"pipeline.emitter is missing required keys: {', '.join(missing)}."
        )
    if not isinstance(section["enabled"], bool):
        raise EmitterConfigError("pipeline.emitter.enabled must be a boolean.")
    return EmitterConfig(
        enabled=bool(section["enabled"]),
        step_period_ns=step_period_ns,
        latency_steps=int(section["latency_steps"]),
        min_spacing_ns=int(round(float(section["min_spacing_ms"]) * NS_PER_MS)),
        sender_spacing_fraction=float(section["sender_spacing_fraction"]),
        max_pending_batches=int(section["max_pending_batches"]),
        wait_strategy=str(section["wait_strategy"]),
        invalidation_threshold_ns=int(
            round(float(section["large_overrun_invalidation_ms"]) * NS_PER_MS)
        ),
        interruption_recovery_limit=recovery_limit(
            section["interruption_recovery_limit"], "pipeline.emitter"),
        interruption_recovery_window_ns=int(
            round(float(section["interruption_recovery_window_s"]) * NS_PER_S)
        ),
    )


def load_emitter_config(
    project_root: Path,
    step_period_ns: int,
    *,
    latency_steps: int | None = None,
    min_spacing_ms: float | None = None,
) -> EmitterConfig:
    """Read and validate the emitter for a baseline or selected timing grid."""
    import yaml  # lazily, so the release arithmetic stays dependency-free

    path = Path(project_root) / "config" / "pipeline.yaml"
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except FileNotFoundError as error:
        raise EmitterConfigError(f"Missing pipeline configuration file: {path}") from error
    if latency_steps is not None:
        document["pipeline"]["emitter"]["latency_steps"] = latency_steps
    if min_spacing_ms is not None:
        document["pipeline"]["emitter"]["min_spacing_ms"] = min_spacing_ms
    return build_emitter_config(document, step_period_ns)
