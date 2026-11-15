'`pure_python` backend: stdlib sockets, no compiled artifact, no vendored code.'

from __future__ import annotations

import socket
import threading
from typing import Final

from . import (
    BackendError,
    BackendUnsupported,
    TransportStats,
    VideoStreamConfig,
)

#: Anything larger cannot be a single IPv4 UDP datagram.
MAX_DATAGRAM_BYTES: Final = 65507


class PurePythonDatagramSender:
    """One outbound UDP stream.

    Unconnected `sendto`, for the same reason the native backend defaults to
    unconnected: a connected UDP socket fails its next send with ECONNREFUSED
    when nothing is listening, and a sensor stream must not stop because the
    tracker has not started yet.
    """

    def __init__(self, host: str, port: int, send_buffer_bytes: int = 0) -> None:
        self.destination = (host, port)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if send_buffer_bytes:
            self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, send_buffer_bytes)
        self._packets = 0
        self._bytes = 0
        self._errors = 0
        self._closed = False

    def send(self, data: bytes) -> None:
        if self._closed:
            raise BackendError(f"datagram sender {self.destination}: used after close().")
        if len(data) > MAX_DATAGRAM_BYTES:
            self._errors += 1
            raise BackendError(
                f"datagram sender {self.destination}: {len(data)} bytes exceeds the "
                f"{MAX_DATAGRAM_BYTES}-byte IPv4 UDP payload maximum."
            )
        try:
            sent = self._socket.sendto(data, self.destination)
        except OSError as error:
            self._errors += 1
            raise BackendError(
                f"datagram sender {self.destination}: send of {len(data)} bytes "
                f"failed: {error}"
            ) from error
        self._packets += 1
        self._bytes += sent

    def stats(self) -> TransportStats:
        return TransportStats(packets=self._packets, bytes=self._bytes, errors=self._errors)

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._socket.close()


class PurePythonDatagramReceiver:
    """One inbound UDP stream with a bounded blocking wait.

    `settimeout` makes `recvfrom` return control on a schedule, which bounds
    shutdown latency. Python's socket recv releases the GIL while it waits, so
    the command thread costs the simulation loop nothing while idle.
    """

    def __init__(self, bind_host: str, port: int, timeout_ms: int,
                 receive_buffer_bytes: int = 0,
                 max_datagram_bytes: int = MAX_DATAGRAM_BYTES) -> None:
        if timeout_ms <= 0:
            raise BackendError(
                "receive timeout must be positive: an untimed blocking receive cannot "
                "be shut down without closing the socket underneath it."
            )
        self.endpoint = (bind_host, port)
        self.max_datagram_bytes = max_datagram_bytes
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if receive_buffer_bytes:
            self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, receive_buffer_bytes)
        try:
            self._socket.bind((bind_host, port))
        except OSError as error:
            self._socket.close()
            raise BackendError(f"failed to bind {bind_host}:{port}: {error}") from error
        self._socket.settimeout(timeout_ms / 1000.0)
        self._packets = 0
        self._bytes = 0
        self._errors = 0
        self._closed = False

    def receive(self) -> bytes | None:
        if self._closed:
            raise BackendError(f"datagram receiver {self.endpoint}: used after close().")
        try:
            data, _source = self._socket.recvfrom(self.max_datagram_bytes)
        except socket.timeout:
            return None
        except OSError as error:
            # A close from another thread races with a blocked recv; that is a
            # normal shutdown, not a failure worth raising into the caller.
            if self._closed:
                return None
            self._errors += 1
            raise BackendError(
                f"datagram receiver {self.endpoint}: receive failed: {error}"
            ) from error
        self._packets += 1
        self._bytes += len(data)
        return data

    def stats(self) -> TransportStats:
        return TransportStats(packets=self._packets, bytes=self._bytes, errors=self._errors)

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._socket.close()


class PurePythonBackend:
    """Telemetry and command transport with no compiled dependency."""

    name = "pure_python"

    def __init__(self, send_buffer_bytes: int = 0, receive_buffer_bytes: int = 0,
                 max_datagram_bytes: int = MAX_DATAGRAM_BYTES, **_ignored: object) -> None:
        # Extra keys are tolerated so one `transport:` block in network.yaml can
        # feed either backend without the config knowing which is selected.
        self.send_buffer_bytes = send_buffer_bytes
        self.receive_buffer_bytes = receive_buffer_bytes
        self.max_datagram_bytes = max_datagram_bytes
        self._open: list[object] = []
        self._lock = threading.Lock()

    def _track(self, handle):  # type: ignore[no-untyped-def]
        with self._lock:
            self._open.append(handle)
        return handle

    def open_video_sender(self, config: VideoStreamConfig):  # type: ignore[no-untyped-def]
        raise BackendUnsupported(
            f"the pure_python backend does not implement RFC 4175 video, so it cannot "
            f"open the stream to {config.host}:{config.port}. Select "
            f"`backend: udp_rtp` in config/network.yaml for video, or run a "
            f"telemetry-only scenario. See src/eo_network/backends/pure_python.py "
            f"for why this is refused rather than approximated."
        )

    def open_datagram_sender(self, host: str, port: int) -> PurePythonDatagramSender:
        return self._track(PurePythonDatagramSender(host, port, self.send_buffer_bytes))

    def open_datagram_receiver(self, bind_host: str, port: int,
                               timeout_ms: int) -> PurePythonDatagramReceiver:
        return self._track(PurePythonDatagramReceiver(
            bind_host, port, timeout_ms, self.receive_buffer_bytes, self.max_datagram_bytes))

    def close(self) -> None:
        with self._lock:
            handles, self._open = self._open, []
        for handle in handles:
            handle.close()  # type: ignore[attr-defined]
