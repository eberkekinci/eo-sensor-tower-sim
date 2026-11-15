'The transport swap seam.'

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Final, Protocol, runtime_checkable


class BackendError(RuntimeError):
    """A transport backend failed to open, send, or receive."""


class BackendUnsupported(BackendError):
    """The selected backend does not implement a capability this run needs."""


@dataclass(frozen=True)
class VideoStreamConfig:
    """Everything a backend needs to open one outbound video stream."""

    host: str
    port: int
    width_px: int
    height_px: int
    fps_numerator: int
    fps_denominator: int
    rtp_clock_rate_hz: int
    payload_type: int
    ssrc: int
    path_mtu_bytes: int = 1500
    send_buffer_bytes: int = 0


@dataclass(frozen=True)
class TransportStats:
    """Counters a backend exposes for diagnostics. Frames are video-only."""

    packets: int = 0
    bytes: int = 0
    errors: int = 0
    frames: int = 0
    timestamp_resyncs: int = 0


#: Source pixel layouts a video sender must accept. These are names, not codes,
#: so a backend that maps them differently is free to.
SOURCE_BGRA8_COLOR: Final = "bgra8_color"
SOURCE_BGRA8_MONO: Final = "bgra8_mono"
SOURCE_GRAY8: Final = "gray8"
SOURCE_YUYV422: Final = "yuyv422"

SOURCE_FORMATS: Final = (
    SOURCE_BGRA8_COLOR, SOURCE_BGRA8_MONO, SOURCE_GRAY8, SOURCE_YUYV422,
)


@runtime_checkable
class VideoSender(Protocol):
    """One outbound video stream."""

    def send_frame(self, data: bytes, source_format: str, rtp_timestamp: int) -> None:
        """Convert, packetize and send one frame. Raises `BackendError` on failure."""

    def sdp(self) -> str:
        'Session description for this stream, for an external receiver.'

    def stats(self) -> TransportStats:
        ...

    def close(self) -> None:
        ...


@runtime_checkable
class DatagramSender(Protocol):
    """One outbound datagram stream."""

    def send(self, data: bytes) -> None:
        ...

    def stats(self) -> TransportStats:
        ...

    def close(self) -> None:
        ...


@runtime_checkable
class DatagramReceiver(Protocol):
    """One inbound datagram stream."""

    def receive(self) -> bytes | None:
        """One datagram, or `None` if the configured timeout elapsed first."""

    def stats(self) -> TransportStats:
        ...

    def close(self) -> None:
        ...


@runtime_checkable
class TransportBackend(Protocol):
    """A complete transport implementation."""

    name: str

    def open_video_sender(self, config: VideoStreamConfig) -> VideoSender:
        ...

    def open_datagram_sender(self, host: str, port: int) -> DatagramSender:
        ...

    def open_datagram_receiver(self, bind_host: str, port: int,
                               timeout_ms: int) -> DatagramReceiver:
        ...

    def close(self) -> None:
        ...


#: Backend constructors, keyed by the name used in `config/network.yaml`.
#: Imported lazily so that selecting `pure_python` never requires the compiled
#: bridge to exist, and vice versa.
def _build_udp_rtp(settings: dict[str, Any]) -> TransportBackend:
    from .native import NativeUdpRtpBackend
    return NativeUdpRtpBackend(**settings)


def _build_pure_python(settings: dict[str, Any]) -> TransportBackend:
    from .pure_python import PurePythonBackend
    return PurePythonBackend(**settings)


BACKENDS: Final[dict[str, Callable[[dict[str, Any]], TransportBackend]]] = {
    "udp_rtp": _build_udp_rtp,
    "pure_python": _build_pure_python,
}


def build_backend(name: str, settings: dict[str, Any] | None = None) -> TransportBackend:
    """Construct the named backend, failing with the list of legal names."""
    try:
        factory = BACKENDS[name]
    except KeyError:
        raise BackendError(
            f"unknown network backend {name!r}. Registered backends: "
            f"{', '.join(sorted(BACKENDS))}. Add one by registering a factory in "
            f"src/eo_network/backends/__init__.py."
        ) from None
    return factory(dict(settings or {}))


__all__ = [
    "BACKENDS", "BackendError", "BackendUnsupported", "DatagramReceiver", "DatagramSender",
    "SOURCE_BGRA8_COLOR", "SOURCE_BGRA8_MONO", "SOURCE_FORMATS", "SOURCE_GRAY8",
    "SOURCE_YUYV422", "TransportBackend", "TransportStats", "VideoSender",
    "VideoStreamConfig", "build_backend",
]
