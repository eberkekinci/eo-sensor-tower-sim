'Simulation time to RTP timestamp, and back.'

from __future__ import annotations

from dataclasses import dataclass
from typing import Final

#: RTP timestamps are a 32-bit unsigned field (RFC 3550 §5.1).
RTP_TIMESTAMP_MODULUS: Final = 1 << 32

#: Half the modulus: the largest forward jump `unwrap` treats as forward rather
#: than as a wrap that has already happened.
_HALF_MODULUS: Final = RTP_TIMESTAMP_MODULUS // 2

NS_PER_S: Final = 1_000_000_000


class RtpClockError(ValueError):
    """Raised when a clock configuration cannot represent the timing grid exactly."""


@dataclass(frozen=True)
class RtpClock:
    """Simulation-time to RTP-timestamp mapping for one stream family."""

    clock_rate_hz: int
    epoch_offset_ticks: int = 0

    def __post_init__(self) -> None:
        if self.clock_rate_hz <= 0:
            raise RtpClockError(
                f"rtp.clock_rate_hz must be positive, got {self.clock_rate_hz!r}."
            )
        if not 0 <= self.epoch_offset_ticks < RTP_TIMESTAMP_MODULUS:
            raise RtpClockError(
                f"rtp.epoch_offset_ticks must fit an unsigned 32-bit RTP timestamp "
                f"(0..{RTP_TIMESTAMP_MODULUS - 1}), got {self.epoch_offset_ticks!r}."
            )

    def ticks_for_ns(self, sim_time_ns: int) -> int:
        """RTP timestamp for a simulation time given in integer nanoseconds.

        Integer nanoseconds rather than float seconds on purpose: the product is
        computed exactly and rounded once, so two callers converting the same
        sample can never disagree by a tick through float accumulation.
        """
        if sim_time_ns < 0:
            raise RtpClockError(
                f"simulation time must not be negative, got {sim_time_ns} ns."
            )
        # Round half-up on an exact integer ratio; no floating point involved.
        ticks = (sim_time_ns * self.clock_rate_hz + NS_PER_S // 2) // NS_PER_S
        return (self.epoch_offset_ticks + ticks) % RTP_TIMESTAMP_MODULUS

    def ticks_for_seconds(self, sim_time_s: float) -> int:
        """RTP timestamp for a simulation time in seconds.

        Convenience for call sites holding `SampleMeta.sim_time_s`. It converts
        to integer nanoseconds first so it agrees with `ticks_for_ns` exactly.
        """
        return self.ticks_for_ns(sim_time_ns(sim_time_s))

    def assert_exact_grid(self, period_ms: float, label: str) -> int:
        """Check that one sampling period maps to a whole number of ticks.

        Returns the tick count. Raises when the mapping would round, because a
        rounded period accumulates a systematic error that is invisible per
        sample and obvious only after minutes of run time.
        """
        exact = period_ms * self.clock_rate_hz
        ticks = round(exact / 1000.0)
        if abs(exact / 1000.0 - ticks) > 1e-9:
            raise RtpClockError(
                f"{label}: a {period_ms} ms period at {self.clock_rate_hz} Hz is "
                f"{exact / 1000.0} ticks, which is not a whole number. The RTP clock "
                f"rate and the sampling grid must divide exactly or the stream "
                f"accumulates sub-tick timestamp drift. Choose a clock rate that is a "
                f"multiple of {int(1000.0 / period_ms)} Hz."
            )
        return ticks


def sim_time_ns(sim_time_s: float) -> int:
    """Simulation seconds to integer nanoseconds, rounded once, at the boundary.

    Webots reports simulation time as a float. Everything downstream of this
    call uses integer nanoseconds so that the wire representation, the RTP
    timestamp, and any comparison between them are all derived from one rounding.
    """
    if sim_time_s < 0.0:
        raise RtpClockError(f"simulation time must not be negative, got {sim_time_s!r} s.")
    return round(sim_time_s * NS_PER_S)


def unwrap(previous_unwrapped: int, current_ticks: int) -> int:
    """Extend a wrapped 32-bit RTP timestamp into a monotonic tick count.

    A consumer-side helper, exercised by the test receivers. `current_ticks` is
    the wrapped value just received; `previous_unwrapped` is the last value this
    function returned. A forward step of less than half the modulus is treated
    as forward, anything else as a wrap, which is the standard RFC 3550
    reconstruction and is unambiguous for any stream sampled faster than once
    per 6.6 hours.
    """
    base = previous_unwrapped - (previous_unwrapped % RTP_TIMESTAMP_MODULUS)
    candidate = base + current_ticks
    if candidate < previous_unwrapped - _HALF_MODULUS:
        return candidate + RTP_TIMESTAMP_MODULUS
    if candidate > previous_unwrapped + _HALF_MODULUS:
        return candidate - RTP_TIMESTAMP_MODULUS
    return candidate
