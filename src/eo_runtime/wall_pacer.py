'Absolute-deadline wall pacer for the EO synchronous Supervisor.'

from __future__ import annotations

import time
from array import array
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Final

from eo_runtime.host import monotonic_ns as host_monotonic_ns

NS_PER_MS: Final = 1_000_000
NS_PER_S: Final = 1_000_000_000
WAIT_STRATEGIES: Final = frozenset({"sleep_then_spin", "sleep_only"})


class PacerConfigError(ValueError):
    """Raised when the configured pacing parameters are unusable."""


class RunInvalidated(RuntimeError):
    """Raised when a release is later than the approved invalidation threshold.

    A large interruption (suspend, debugger pause, extended loss of scheduling)
    must invalidate the run rather than trigger an uncontrolled catch-up burst.
    """

    def __init__(self, step_index: int, lateness_ns: int, threshold_ns: int,
                 at_ns: int = 0) -> None:
        self.step_index = step_index
        self.lateness_ns = lateness_ns
        self.threshold_ns = threshold_ns
        self.at_ns = at_ns
        super().__init__(
            f"pacing interruption at step {step_index}: release was "
            f"{lateness_ns / NS_PER_MS:.6f} ms late, above the configured "
            f"{threshold_ns / NS_PER_MS:.6f} ms invalidation threshold"
        )


@dataclass(frozen=True)
class PacerConfig:
    """Project-owned pacing parameters (config/simulation.yaml)."""

    step_period_ns: int
    invalidation_threshold_ns: int
    spin_guard_ns: int
    wait_strategy: str = "sleep_then_spin"
    max_catch_up_per_step_ns: int = 0
    full_catch_up_threshold_ns: int = 0
    # Interruption recovery. The run stays invalidated, but up to `limit`
    # interruptions within the trailing wall `window` re-anchor the schedule at
    # the late release instead of stopping. 0 keeps the stop-on-first behaviour.
    interruption_recovery_limit: int = 0
    interruption_recovery_window_ns: int = 0

    def __post_init__(self) -> None:
        for name in ("step_period_ns", "invalidation_threshold_ns", "spin_guard_ns",
                     "max_catch_up_per_step_ns", "full_catch_up_threshold_ns",
                     "interruption_recovery_limit", "interruption_recovery_window_ns"):
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool):
                raise PacerConfigError(f"{name} must be an integer number of nanoseconds.")
        if self.step_period_ns <= 0:
            raise PacerConfigError("step_period_ns must be positive.")
        if self.invalidation_threshold_ns <= 0:
            raise PacerConfigError("invalidation_threshold_ns must be positive.")
        if self.spin_guard_ns < 0:
            raise PacerConfigError("spin_guard_ns must not be negative.")
        if self.spin_guard_ns >= self.step_period_ns:
            raise PacerConfigError("spin_guard_ns must be smaller than step_period_ns.")
        if self.invalidation_threshold_ns <= self.step_period_ns:
            raise PacerConfigError(
                "invalidation_threshold_ns must exceed one step period; a single late "
                "step is ordinary overshoot, not a large interruption."
            )
        if not 0 <= self.max_catch_up_per_step_ns < self.step_period_ns:
            raise PacerConfigError(
                "max_catch_up_per_step_ns must be at least zero and smaller than step_period_ns; "
                "0 disables rate limiting and recovers all lateness on the next step."
            )
        if self.full_catch_up_threshold_ns < 0:
            raise PacerConfigError("full_catch_up_threshold_ns must not be negative.")
        if self.max_catch_up_per_step_ns and not self.full_catch_up_threshold_ns:
            raise PacerConfigError(
                "full_catch_up_threshold_ns must be set whenever catch-up is rate limited, so "
                "a large transient can never accumulate behind the rate limit."
            )
        if 0 < self.full_catch_up_threshold_ns >= self.invalidation_threshold_ns:
            raise PacerConfigError(
                "full_catch_up_threshold_ns must be below invalidation_threshold_ns; otherwise "
                "rate limiting stays engaged right up to the point the run is invalidated."
            )
        if self.wait_strategy not in WAIT_STRATEGIES:
            raise PacerConfigError(
                f"wait_strategy must be one of {sorted(WAIT_STRATEGIES)}; got {self.wait_strategy!r}."
            )
        if self.interruption_recovery_limit < 0:
            raise PacerConfigError("interruption_recovery_limit must not be negative.")
        if self.interruption_recovery_limit and self.interruption_recovery_window_ns <= 0:
            raise PacerConfigError(
                "interruption_recovery_window must be positive when recovery is enabled.")


def load_pacer_config(
    project_root: Path, *, step_period_ns: int | None = None
) -> PacerConfig:
    'Read project-owned pacing parameters for the selected timing grid.'
    import yaml  # imported lazily so the arithmetic stays dependency-free

    path = project_root / "config" / "simulation.yaml"
    try:
        document = yaml.safe_load(path.read_text(encoding="utf-8"))
    except FileNotFoundError as error:
        raise PacerConfigError(f"Missing pacing configuration file: {path}") from error
    try:
        pacing = document["simulation"]["realtime_pacing"]
        step_ms = document["simulation"]["basic_time_step_ms"]
    except (KeyError, TypeError) as error:
        raise PacerConfigError(
            f"{path} must define simulation.basic_time_step_ms and simulation.realtime_pacing."
        ) from error
    for key in ("step_period_ns", "spin_guard_ns", "large_overrun_invalidation_ms",
                "wait_strategy", "max_catch_up_per_step_ns",
                "full_catch_up_threshold_ms", "interruption_recovery_limit",
                "interruption_recovery_window_s"):
        if pacing.get(key) is None:
            raise PacerConfigError(f"{path}: simulation.realtime_pacing.{key} must be set.")
    baseline_step_ns = int(step_ms) * NS_PER_MS
    if pacing["step_period_ns"] != baseline_step_ns:
        raise PacerConfigError(
            f"{path}: realtime_pacing.step_period_ns ({pacing['step_period_ns']}) must equal "
            f"basic_time_step_ms ({step_ms}) expressed in nanoseconds."
        )
    selected_step_ns = int(pacing["step_period_ns"]) if step_period_ns is None else step_period_ns
    if isinstance(selected_step_ns, bool) or not isinstance(selected_step_ns, int)\
            or selected_step_ns <= 0:
        raise PacerConfigError("step_period_ns override must be a positive integer.")
    return PacerConfig(
        step_period_ns=selected_step_ns,
        invalidation_threshold_ns=int(round(float(pacing["large_overrun_invalidation_ms"]) * NS_PER_MS)),
        spin_guard_ns=int(pacing["spin_guard_ns"]),
        wait_strategy=str(pacing["wait_strategy"]),
        max_catch_up_per_step_ns=int(pacing["max_catch_up_per_step_ns"]),
        full_catch_up_threshold_ns=int(
            round(float(pacing["full_catch_up_threshold_ms"]) * NS_PER_MS)
        ),
        interruption_recovery_limit=recovery_limit(pacing["interruption_recovery_limit"], path),
        interruption_recovery_window_ns=int(
            round(float(pacing["interruption_recovery_window_s"]) * NS_PER_S)
        ),
    )


def recovery_limit(value: object, source: object) -> int:
    """Strict integer count; a boolean or fraction is a configuration error."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise PacerConfigError(f"{source}: interruption_recovery_limit must be an integer.")
    return value


class AbsoluteDeadlinePacer:
    """Release synchronous steps on `epoch_ns + step_index * step_period_ns`.

    Instrumentation is buffered in compact integer arrays and written once at the
    end of the run: no file, network, or conversion work is placed on the pacing
    critical path.
    """

    def __init__(
        self,
        config: PacerConfig,
        clock: Callable[[], int] = host_monotonic_ns,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.config = config
        self._clock = clock
        self._sleep = sleep
        self._epoch_ns: int | None = None
        self._step_index = array("q")
        self._deadline_rel_ns = array("q")
        self._release_rel_ns = array("q")
        self._lateness_ns = array("q")
        self._sleep_ns = array("q")
        self._spin_ns = array("q")
        self._last_release_ns: int | None = None
        self.late_releases = 0
        self.zero_wait_releases = 0
        self.shortened_waits = 0
        self.rate_limited_releases = 0
        self.full_catch_up_releases = 0
        self.max_lateness_ns = 0
        # The FIRST interruption; it invalidates the run permanently, recovered or not.
        self.invalidation: dict[str, int] | None = None
        self.interruptions: list[RunInvalidated] = []
        self.recoveries = 0
        self._origin_ns: int | None = None

    @property
    def epoch_ns(self) -> int:
        if self._epoch_ns is None:
            raise RuntimeError("Pacer epoch has not been established; call start() first.")
        return self._epoch_ns

    @property
    def released_steps(self) -> int:
        return len(self._step_index)

    def start(self, epoch_ns: int | None = None) -> int:
        """Fix the epoch once. Step 0 is the step released at the epoch.

        Only `reanchor()`, after an interruption has invalidated the run, moves it.
        """
        if self._epoch_ns is not None:
            raise RuntimeError("Pacer epoch is immutable and was already established.")
        self._epoch_ns = self._clock() if epoch_ns is None else int(epoch_ns)
        self._origin_ns = self._epoch_ns
        return self._epoch_ns

    def reanchor(self, step_index: int, release_ns: int) -> int:
        """Shift the schedule so `step_index` is due at `release_ns`; returns the shift.

        Used only after an interruption has invalidated the run: later deadlines
        stay absolute on the shifted grid, so there is no catch-up burst and no
        accumulating drift. Instrumentation stays relative to the original start.
        """
        shift_ns = release_ns - self.deadline_ns(step_index)
        self._epoch_ns = self.epoch_ns + shift_ns
        return shift_ns

    def deadline_ns(self, step_index: int) -> int:
        """Absolute deadline for `step_index`, always derived from the epoch."""
        if step_index < 0:
            raise ValueError("step_index must not be negative.")
        return self.epoch_ns + step_index * self.config.step_period_ns

    def record_release(self, step_index: int, release_ns: int) -> int:
        """Record a release that required no wait (for example the epoch step)."""
        return self._commit(step_index, self.deadline_ns(step_index), release_ns, 0, 0)

    def wait_for(self, step_index: int) -> int:
        """Block until this step's release target, then return the release time.

        The target is the absolute deadline, except that recovery from earlier
        lateness is rate limited: a release is never issued more than
        `max_catch_up_per_step_ns` earlier than one full period after the previous
        release. That puts a hard floor of `step_period_ns - max_catch_up_per_step_ns`
        on release spacing, so a single overrun is slewed across the following steps
        instead of delivering two steps back to back. Deadlines stay absolute, so the
        schedule still returns to the epoch grid and drift does not accumulate.
        """
        deadline_ns = self.deadline_ns(step_index)
        target_ns = deadline_ns
        if self.config.max_catch_up_per_step_ns and self._last_release_ns is not None:
            # Two regimes, as NTP separates slewing from stepping. Ordinary lateness is
            # recovered gradually so a single expensive step is not paid back as a
            # back-to-back release pair. Lateness beyond the threshold is recovered
            # immediately, so a large transient can never accumulate behind the limit
            # and disable the very floor it is meant to enforce.
            current_lateness_ns = self._last_release_ns - self.deadline_ns(step_index - 1)
            if current_lateness_ns <= self.config.full_catch_up_threshold_ns:
                floor_ns = (
                    self._last_release_ns
                    + self.config.step_period_ns
                    - self.config.max_catch_up_per_step_ns
                )
                if floor_ns > target_ns:
                    target_ns = floor_ns
                    self.rate_limited_releases += 1
            else:
                self.full_catch_up_releases += 1
        deadline_ns = target_ns
        entry_ns = self._clock()
        sleep_ns = 0
        spin_ns = 0
        if entry_ns >= deadline_ns:
            self.zero_wait_releases += 1
        else:
            if entry_ns > deadline_ns - self.config.step_period_ns:
                # The previous release overshot, so this wait is intentionally
                # shorter than a nominal period. Drift is corrected, not carried.
                self.shortened_waits += 1
            wake_target_ns = deadline_ns - self.config.spin_guard_ns
            if self.config.wait_strategy == "sleep_only":
                wake_target_ns = deadline_ns
            if entry_ns < wake_target_ns:
                sleep_ns = wake_target_ns - entry_ns
                self._sleep(sleep_ns / NS_PER_S)
            if self.config.wait_strategy == "sleep_then_spin":
                spin_start_ns = self._clock()
                while self._clock() < deadline_ns:
                    pass
                spin_ns = max(0, self._clock() - spin_start_ns)
        release_ns = self._clock()
        return self._commit(
            step_index, self.deadline_ns(step_index), release_ns, sleep_ns, spin_ns
        )

    def _commit(
        self, step_index: int, deadline_ns: int, release_ns: int, sleep_ns: int, spin_ns: int
    ) -> int:
        lateness_ns = release_ns - deadline_ns
        self._last_release_ns = release_ns
        self._step_index.append(step_index)
        self._deadline_rel_ns.append(deadline_ns - self._origin_ns)
        self._release_rel_ns.append(release_ns - self._origin_ns)
        self._lateness_ns.append(lateness_ns)
        self._sleep_ns.append(sleep_ns)
        self._spin_ns.append(spin_ns)
        if lateness_ns > 0:
            self.late_releases += 1
        if lateness_ns > self.max_lateness_ns:
            self.max_lateness_ns = lateness_ns
        if lateness_ns > self.config.invalidation_threshold_ns:
            interruption = RunInvalidated(
                step_index, lateness_ns, self.config.invalidation_threshold_ns, release_ns)
            self.interruptions.append(interruption)
            if self.invalidation is None:
                self.invalidation = {
                    "step_index": step_index,
                    "lateness_ns": lateness_ns,
                    "threshold_ns": self.config.invalidation_threshold_ns,
                }
            if not self._recoverable(release_ns):
                raise interruption
            # Resume from this late release; skipped wall time is never paid back.
            self.reanchor(step_index, release_ns)
            self.recoveries += 1
        return release_ns

    def _recoverable(self, now_ns: int) -> bool:
        """True while recent interruptions stay within the configured allowance."""
        limit = self.config.interruption_recovery_limit
        if not limit:
            return False
        since_ns = now_ns - self.config.interruption_recovery_window_ns
        recent = sum(1 for item in self.interruptions if item.at_ns > since_ns)
        return recent <= limit

    @property
    def lateness_ns_series(self) -> array:
        """Per-release lateness, oldest first (read-only view for analysis/tests)."""
        return self._lateness_ns

    @property
    def release_rel_ns_series(self) -> array:
        """Per-release offset from the original epoch, oldest first."""
        return self._release_rel_ns

    def summary(self) -> dict[str, float | int | str]:
        released = self.released_steps
        return {
            "released_steps": released,
            "step_period_ns": self.config.step_period_ns,
            "spin_guard_ns": self.config.spin_guard_ns,
            "wait_strategy": self.config.wait_strategy,
            "invalidation_threshold_ns": self.config.invalidation_threshold_ns,
            "late_releases": self.late_releases,
            "zero_wait_releases": self.zero_wait_releases,
            "shortened_waits": self.shortened_waits,
            "rate_limited_releases": self.rate_limited_releases,
            "full_catch_up_releases": self.full_catch_up_releases,
            "full_catch_up_threshold_ns": self.config.full_catch_up_threshold_ns,
            "max_catch_up_per_step_ns": self.config.max_catch_up_per_step_ns,
            "max_lateness_ms": self.max_lateness_ns / NS_PER_MS,
            "final_lateness_ms": (self._lateness_ns[-1] / NS_PER_MS) if released else 0.0,
            "invalidated": int(self.invalidation is not None),
            "invalidated_at_step": -1 if self.invalidation is None else self.invalidation["step_index"],
            "interruptions": len(self.interruptions),
            "interruption_recoveries": self.recoveries,
            "interruption_recovery_limit": self.config.interruption_recovery_limit,
            "interruption_recovery_window_s": self.config.interruption_recovery_window_ns / NS_PER_S,
        }

    def write_csv(self, path: Path) -> None:
        """Flush buffered pacing instrumentation after the measurement window."""
        with path.open("w", encoding="utf-8", newline="") as handle:
            handle.write(
                "step_index,deadline_rel_s,release_rel_s,lateness_ms,sleep_ms,spin_ms,"
                "zero_wait,shortened_wait\n"
            )
            period_ns = self.config.step_period_ns
            for index in range(self.released_steps):
                deadline_rel = self._deadline_rel_ns[index]
                release_rel = self._release_rel_ns[index]
                sleep_ns = self._sleep_ns[index]
                spin_ns = self._spin_ns[index]
                handle.write(
                    f"{self._step_index[index]},{deadline_rel / NS_PER_S:.9f},"
                    f"{release_rel / NS_PER_S:.9f},{self._lateness_ns[index] / NS_PER_MS:.6f},"
                    f"{sleep_ns / NS_PER_MS:.6f},{spin_ns / NS_PER_MS:.6f},"
                    f"{int(sleep_ns == 0 and spin_ns == 0)},"
                    f"{int(0 < sleep_ns + spin_ns < period_ns)}\n"
                )
