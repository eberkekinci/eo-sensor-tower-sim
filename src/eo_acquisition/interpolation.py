"""Optional pan/tilt interpolation stage.

OPTIONAL AND OFF THE NATIVE PATH. Nothing in the native acquisition path calls
this; a consumer opts in when it needs a joint state at a simulation time that
falls between two 125 Hz measurements.

Interpolated output is distinguishable three ways: it is a different type
(`InterpolatedPanTiltState`), it carries `Provenance.INTERPOLATED`, and it is
published on its own stream name (`pan_tilt_state_interpolated`). It also names
the two native sequence numbers it was built from, so the measured endpoints are
always recoverable.

The stage never extrapolates. A request outside the bracketed interval returns
`None` and is logged, rather than inventing a plausible-looking value.
"""

from __future__ import annotations

from typing import Final

from . import device_table as dt
from .diagnostics import EVENT_INTERPOLATION_UNAVAILABLE, DiagnosticLog
from .samples import InterpolatedPanTiltState, PanTiltState, Provenance, SampleMeta

INTERPOLATION_METHOD: Final = "linear"


class PanTiltInterpolator:
    """Linear interpolation between the two most recent native joint states."""

    def __init__(self, diagnostics: DiagnosticLog,
                 stream: str = dt.STREAM_PAN_TILT_INTERPOLATED) -> None:
        self.stream = stream
        self.method = INTERPOLATION_METHOD
        self.diagnostics = diagnostics
        self._previous: PanTiltState | None = None
        self._latest: PanTiltState | None = None
        self._seq = 0

    @property
    def seq(self) -> int:
        return self._seq

    @property
    def bracket(self) -> tuple[PanTiltState | None, PanTiltState | None]:
        """The two most recent native samples, oldest first; the usable interval."""
        return self._previous, self._latest

    def push(self, native: PanTiltState) -> None:
        """Feed one measured joint state. Interpolated samples are never fed back."""
        if native.meta.provenance is not Provenance.NATIVE:
            raise ValueError(
                f"{self.stream}: only native samples may be pushed; got "
                f"{native.meta.provenance.value} from stream {native.meta.stream!r}."
            )
        if self._latest is not None and native.meta.sim_time_s <= self._latest.meta.sim_time_s:
            raise ValueError(
                f"{self.stream}: native samples must arrive in increasing simulation time "
                f"({self._latest.meta.sim_time_s} -> {native.meta.sim_time_s})."
            )
        self._previous, self._latest = self._latest, native

    def at(self, sim_time_s: float) -> InterpolatedPanTiltState | None:
        """Interpolate at `sim_time_s`, or return `None` if it is not bracketed."""
        if self._previous is None or self._latest is None:
            self.diagnostics.record(
                sim_time_s, self.stream, EVENT_INTERPOLATION_UNAVAILABLE,
                "fewer than two native joint-state samples have been pushed",
            )
            return None
        start, end = self._previous, self._latest
        interval_s = end.meta.sim_time_s - start.meta.sim_time_s
        if not start.meta.sim_time_s <= sim_time_s <= end.meta.sim_time_s:
            self.diagnostics.record(
                sim_time_s, self.stream, EVENT_INTERPOLATION_UNAVAILABLE,
                f"requested time is outside the bracketed interval "
                f"[{start.meta.sim_time_s:.6f}, {end.meta.sim_time_s:.6f}] s; "
                "this stage never extrapolates",
            )
            return None
        fraction = 0.0 if interval_s == 0.0 else (sim_time_s - start.meta.sim_time_s) / interval_s
        sample = InterpolatedPanTiltState(
            meta=SampleMeta(self.stream, self._seq, sim_time_s, Provenance.INTERPOLATED),
            pan_rad=start.pan_rad + (end.pan_rad - start.pan_rad) * fraction,
            tilt_rad=start.tilt_rad + (end.tilt_rad - start.tilt_rad) * fraction,
            from_seq=start.meta.seq,
            to_seq=end.meta.seq,
            fraction=fraction,
            source_interval_s=interval_s,
        )
        self._seq += 1
        return sample
