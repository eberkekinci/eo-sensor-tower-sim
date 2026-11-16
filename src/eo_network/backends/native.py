'`udp_rtp` backend: ctypes over `native/eo_net_bridge`, over `external/udp_rtp`.'

from __future__ import annotations

import ctypes
import threading
from ctypes import (
    POINTER, c_char, c_char_p, c_int, c_size_t, c_uint8, c_uint16, c_uint32,
    c_uint64, c_void_p,
)
from pathlib import Path
from typing import Any, Final

from eo_runtime.host import default_bridge_library_path, wrong_platform_library

from . import (
    SOURCE_BGRA8_COLOR,
    SOURCE_BGRA8_MONO,
    SOURCE_GRAY8,
    SOURCE_YUYV422,
    BackendError,
    TransportStats,
    VideoStreamConfig,
)

#: Must match `enum eo_net_source_format` in native/eo_net_bridge/include.
_SOURCE_CODES: Final = {
    SOURCE_BGRA8_COLOR: 0,
    SOURCE_BGRA8_MONO: 1,
    SOURCE_GRAY8: 2,
    SOURCE_YUYV422: 3,
}

_EO_NET_OK: Final = 0
_EO_NET_ERR_TIMEOUT: Final = -8

#: Generous: the vendored SDP subset for one raw-video media description is a
#: few hundred bytes. A too-small buffer is reported, never truncated.
_SDP_BUFFER_BYTES: Final = 4096

#: Checkout-relative bridge for this OS: libeo_net_bridge.so (Linux),
#: eo_net_bridge.dll (Windows) or libeo_net_bridge.dylib (macOS).
DEFAULT_LIBRARY_PATH: Final = default_bridge_library_path().as_posix()

#: Built by scripts/build.py.
_BUILD_HINT: Final = (
    "Build it with `python scripts/build.py`, or set "
    "network.backends.udp_rtp.library_path in config/network.yaml, or select "
    "`backend: pure_python` for a telemetry-only run."
)


class _RtpVideoSenderConfig(ctypes.Structure):
    """Mirrors `eo_rtp_video_sender_config`. Field ORDER must match the header."""

    _fields_ = [
        ("host", c_char_p),
        ("port", c_uint16),
        ("width", c_uint16),
        ("height", c_uint16),
        ("fps_numerator", c_uint32),
        ("fps_denominator", c_uint32),
        ("rtp_clock_rate", c_uint32),
        ("payload_type", c_uint8),
        ("ssrc", c_uint32),
        ("path_mtu_bytes", c_uint32),
        ("send_buffer_bytes", c_uint32),
        ("connect_to_destination", c_uint8),
    ]


class _RtpVideoStats(ctypes.Structure):
    _fields_ = [
        ("frames_sent", c_uint64),
        ("packets_sent", c_uint64),
        ("bytes_sent", c_uint64),
        ("send_errors", c_uint64),
        ("timestamp_resyncs", c_uint64),
    ]


class _UdpStats(ctypes.Structure):
    _fields_ = [("packets", c_uint64), ("bytes", c_uint64), ("errors", c_uint64)]


def _load_library(library_path: str | Path) -> ctypes.CDLL:
    """Load the bridge and declare every signature.

    Declaring `argtypes`/`restype` is not optional: without them ctypes assumes
    `int` returns and truncates the 64-bit handle pointers to 32 bits, which
    fails as a segmentation fault at the first call rather than as an error.
    """
    path = Path(library_path)
    if not path.is_absolute():
        from eo_runtime.paths import resolve_resource
        path = resolve_resource(path)
    mismatch = wrong_platform_library(path)
    if mismatch:
        raise BackendError(f"{mismatch} {_BUILD_HINT}")
    if not path.exists():
        raise BackendError(
            f"the udp_rtp backend needs the compiled bridge at {path}, which does not "
            f"exist. {_BUILD_HINT}"
        )
    try:
        # CDLL, never PyDLL: CDLL releases the GIL for the call's duration.
        library = ctypes.CDLL(str(path))
    except OSError as error:
        raise BackendError(f"failed to load {path}: {error}. {_BUILD_HINT}") from error

    library.eo_net_status_name.argtypes = [c_int]
    library.eo_net_status_name.restype = c_char_p
    library.eo_net_last_error.argtypes = []
    library.eo_net_last_error.restype = c_char_p

    library.eo_rtp_video_sender_create.argtypes = [
        POINTER(_RtpVideoSenderConfig), POINTER(c_int)]
    library.eo_rtp_video_sender_create.restype = c_void_p
    library.eo_rtp_video_sender_send_frame.argtypes = [
        c_void_p, c_char_p, c_size_t, c_int, c_uint32]
    library.eo_rtp_video_sender_send_frame.restype = c_int
    library.eo_rtp_video_sender_sdp.argtypes = [
        c_void_p, POINTER(c_char), c_size_t, POINTER(c_size_t)]
    library.eo_rtp_video_sender_sdp.restype = c_int
    library.eo_rtp_video_sender_stats.argtypes = [c_void_p, POINTER(_RtpVideoStats)]
    library.eo_rtp_video_sender_stats.restype = c_int
    library.eo_rtp_video_sender_destroy.argtypes = [c_void_p]
    library.eo_rtp_video_sender_destroy.restype = None

    library.eo_udp_sender_create.argtypes = [
        c_char_p, c_uint16, c_uint32, c_uint32, c_uint8, POINTER(c_int)]
    library.eo_udp_sender_create.restype = c_void_p
    library.eo_udp_sender_send.argtypes = [c_void_p, c_char_p, c_size_t]
    library.eo_udp_sender_send.restype = c_int
    library.eo_udp_sender_stats.argtypes = [c_void_p, POINTER(_UdpStats)]
    library.eo_udp_sender_stats.restype = c_int
    library.eo_udp_sender_destroy.argtypes = [c_void_p]
    library.eo_udp_sender_destroy.restype = None

    library.eo_udp_receiver_create.argtypes = [
        c_char_p, c_uint16, c_uint32, c_uint32, POINTER(c_int)]
    library.eo_udp_receiver_create.restype = c_void_p
    library.eo_udp_receiver_receive.argtypes = [
        c_void_p, POINTER(c_char), c_size_t, POINTER(c_size_t)]
    library.eo_udp_receiver_receive.restype = c_int
    library.eo_udp_receiver_stats.argtypes = [c_void_p, POINTER(_UdpStats)]
    library.eo_udp_receiver_stats.restype = c_int
    library.eo_udp_receiver_destroy.argtypes = [c_void_p]
    library.eo_udp_receiver_destroy.restype = None
    return library


class _Handle:
    """Shared close-once behaviour for the three handle wrappers."""

    def __init__(self, library: ctypes.CDLL, handle: int, label: str) -> None:
        self._library = library
        self._handle: int | None = handle
        self._label = label

    def _require(self) -> int:
        if self._handle is None:
            raise BackendError(f"{self._label}: used after close().")
        return self._handle

    def _fail(self, status: int, action: str) -> BackendError:
        name = self._library.eo_net_status_name(status).decode("utf-8", "replace")
        detail = self._library.eo_net_last_error().decode("utf-8", "replace")
        return BackendError(f"{self._label}: {action} failed with {name}: {detail}")


class NativeVideoSender(_Handle):
    """One RFC 4175 video stream over the vendored packetizer."""

    def __init__(self, library: ctypes.CDLL, handle: int, config: VideoStreamConfig) -> None:
        super().__init__(library, handle, f"video sender {config.host}:{config.port}")
        self.config = config

    def send_frame(self, data: bytes, source_format: str, rtp_timestamp: int) -> None:
        handle = self._require()
        try:
            code = _SOURCE_CODES[source_format]
        except KeyError:
            raise BackendError(
                f"{self._label}: unknown source format {source_format!r}. Legal: "
                f"{', '.join(sorted(_SOURCE_CODES))}."
            ) from None
        # One call: convert + packetize + send, with the GIL released throughout.
        status = self._library.eo_rtp_video_sender_send_frame(
            handle, data, len(data), code, rtp_timestamp & 0xFFFF_FFFF)
        if status != _EO_NET_OK:
            raise self._fail(status, f"send_frame({len(data)} bytes, {source_format})")

    def sdp(self) -> str:
        handle = self._require()
        buffer = ctypes.create_string_buffer(_SDP_BUFFER_BYTES)
        written = c_size_t(0)
        status = self._library.eo_rtp_video_sender_sdp(
            handle, buffer, _SDP_BUFFER_BYTES, ctypes.byref(written))
        if status != _EO_NET_OK:
            raise self._fail(status, "sdp")
        return buffer.value.decode("utf-8")

    def stats(self) -> TransportStats:
        handle = self._require()
        raw = _RtpVideoStats()
        status = self._library.eo_rtp_video_sender_stats(handle, ctypes.byref(raw))
        if status != _EO_NET_OK:
            raise self._fail(status, "stats")
        return TransportStats(packets=raw.packets_sent, bytes=raw.bytes_sent,
                              errors=raw.send_errors, frames=raw.frames_sent,
                              timestamp_resyncs=raw.timestamp_resyncs)

    def close(self) -> None:
        if self._handle is not None:
            self._library.eo_rtp_video_sender_destroy(self._handle)
            self._handle = None


class NativeDatagramSender(_Handle):
    """One plain UDP stream carrying EOT1 telemetry or metadata datagrams."""

    def send(self, data: bytes) -> None:
        handle = self._require()
        status = self._library.eo_udp_sender_send(handle, data, len(data))
        if status != _EO_NET_OK:
            raise self._fail(status, f"send({len(data)} bytes)")

    def stats(self) -> TransportStats:
        handle = self._require()
        raw = _UdpStats()
        status = self._library.eo_udp_sender_stats(handle, ctypes.byref(raw))
        if status != _EO_NET_OK:
            raise self._fail(status, "stats")
        return TransportStats(packets=raw.packets, bytes=raw.bytes, errors=raw.errors)

    def close(self) -> None:
        if self._handle is not None:
            self._library.eo_udp_sender_destroy(self._handle)
            self._handle = None


class NativeDatagramReceiver(_Handle):
    """The inbound command socket.

    `receive()` blocks up to the configured timeout inside the foreign call, so
    the command thread waits without holding the GIL and without polling.
    """

    def __init__(self, library: ctypes.CDLL, handle: int, label: str,
                 max_datagram_bytes: int) -> None:
        super().__init__(library, handle, label)
        self._buffer = ctypes.create_string_buffer(max_datagram_bytes)
        self._capacity = max_datagram_bytes

    def receive(self) -> bytes | None:
        handle = self._require()
        received = c_size_t(0)
        status = self._library.eo_udp_receiver_receive(
            handle, self._buffer, self._capacity, ctypes.byref(received))
        if status == _EO_NET_ERR_TIMEOUT:
            return None
        if status != _EO_NET_OK:
            raise self._fail(status, "receive")
        return self._buffer.raw[:received.value]

    def stats(self) -> TransportStats:
        handle = self._require()
        raw = _UdpStats()
        status = self._library.eo_udp_receiver_stats(handle, ctypes.byref(raw))
        if status != _EO_NET_OK:
            raise self._fail(status, "stats")
        return TransportStats(packets=raw.packets, bytes=raw.bytes, errors=raw.errors)

    def close(self) -> None:
        if self._handle is not None:
            self._library.eo_udp_receiver_destroy(self._handle)
            self._handle = None


class NativeUdpRtpBackend:
    """`external/udp_rtp` behind the `TransportBackend` protocol."""

    name = "udp_rtp"

    def __init__(self, library_path: str | Path = DEFAULT_LIBRARY_PATH,
                 path_mtu_bytes: int = 1500, send_buffer_bytes: int = 0,
                 receive_buffer_bytes: int = 0, max_datagram_bytes: int = 65535,
                 connect_sockets: bool = False) -> None:
        self.library = _load_library(library_path)
        self.library_path = str(library_path)
        self.path_mtu_bytes = path_mtu_bytes
        self.send_buffer_bytes = send_buffer_bytes
        self.receive_buffer_bytes = receive_buffer_bytes
        self.max_datagram_bytes = max_datagram_bytes
        # Off by default: see `connect_to_destination` in eo_net_bridge.h. A
        # connected UDP socket fails its next send with ECONNREFUSED when no
        # receiver is listening, which would stop a sensor stream merely because
        # the tracker had not started yet.
        self.connect_sockets = bool(connect_sockets)
        # Handles are closed on backend shutdown even if a caller forgets. The
        # lock guards this list only, never a send: sends stay lock-free so two
        # streams never serialise against each other.
        self._open: list[Any] = []
        self._lock = threading.Lock()

    def _track(self, handle: Any) -> Any:
        with self._lock:
            self._open.append(handle)
        return handle

    def _status_error(self, status: int, action: str) -> BackendError:
        name = self.library.eo_net_status_name(status).decode("utf-8", "replace")
        detail = self.library.eo_net_last_error().decode("utf-8", "replace")
        return BackendError(f"{action} failed with {name}: {detail}")

    def open_video_sender(self, config: VideoStreamConfig) -> NativeVideoSender:
        raw = _RtpVideoSenderConfig(
            host=config.host.encode("utf-8"),
            port=config.port,
            width=config.width_px,
            height=config.height_px,
            fps_numerator=config.fps_numerator,
            fps_denominator=config.fps_denominator,
            rtp_clock_rate=config.rtp_clock_rate_hz,
            payload_type=config.payload_type,
            ssrc=config.ssrc,
            path_mtu_bytes=config.path_mtu_bytes or self.path_mtu_bytes,
            send_buffer_bytes=config.send_buffer_bytes or self.send_buffer_bytes,
            connect_to_destination=1 if self.connect_sockets else 0,
        )
        status = c_int(0)
        handle = self.library.eo_rtp_video_sender_create(
            ctypes.byref(raw), ctypes.byref(status))
        if not handle:
            raise self._status_error(
                status.value, f"opening video sender to {config.host}:{config.port}")
        return self._track(NativeVideoSender(self.library, handle, config))

    def open_datagram_sender(self, host: str, port: int) -> NativeDatagramSender:
        status = c_int(0)
        handle = self.library.eo_udp_sender_create(
            host.encode("utf-8"), port, self.path_mtu_bytes, self.send_buffer_bytes,
            1 if self.connect_sockets else 0, ctypes.byref(status))
        if not handle:
            raise self._status_error(status.value, f"opening datagram sender to {host}:{port}")
        return self._track(
            NativeDatagramSender(self.library, handle, f"datagram sender {host}:{port}"))

    def open_datagram_receiver(self, bind_host: str, port: int,
                               timeout_ms: int) -> NativeDatagramReceiver:
        status = c_int(0)
        handle = self.library.eo_udp_receiver_create(
            bind_host.encode("utf-8"), port, self.receive_buffer_bytes, timeout_ms,
            ctypes.byref(status))
        if not handle:
            raise self._status_error(
                status.value, f"opening datagram receiver on {bind_host}:{port}")
        return self._track(NativeDatagramReceiver(
            self.library, handle, f"datagram receiver {bind_host}:{port}",
            self.max_datagram_bytes))

    def close(self) -> None:
        with self._lock:
            handles, self._open = self._open, []
        for handle in handles:
            handle.close()
