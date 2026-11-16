"""Bounded operator receiver and status sender; sockets stay on its worker."""
from __future__ import annotations

import socket
import threading
from collections import Counter, deque

from eo_runtime.host import ignore_udp_connreset

from .config import OperatorConfig
from .protocol import OperatorCodec, OperatorRequest, load_operator_codec


class OperatorSource:
    def __init__(self, config: OperatorConfig, codec: OperatorCodec | None = None) -> None:
        self.config = config
        self.codec = codec or load_operator_codec(config.codec)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Replies go to consoles that may close; on Windows that would otherwise
        # surface as ConnectionResetError on the next recvfrom and stop this worker.
        ignore_udp_connreset(self.socket)
        try:
            self.socket.bind((config.bind_host, config.port))
            self.socket.settimeout(config.receive_timeout_s)
        except OSError:
            self.socket.close()
            raise
        self._pending: deque[OperatorRequest] = deque(maxlen=config.queue_capacity)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._status: dict = {}
        self.stats: Counter = Counter()
        self.error: str | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="operator:udp", daemon=False)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data, peer = self.socket.recvfrom(self.config.max_datagram_bytes + 1)
            except socket.timeout:
                continue
            except OSError as error:
                self.error = f"operator receive failed: {error}"
                return
            try:
                if len(data) > self.config.max_datagram_bytes:
                    raise ValueError("oversized OP1 datagram")
                request = self.codec.decode_request(data)
            except ValueError:
                self.stats["malformed"] += 1
                continue
            with self._lock:
                self.stats["received"] += 1
                if len(self._pending) == self._pending.maxlen:
                    self.stats["dropped_oldest"] += 1
                self._pending.append(request)
                status = dict(self._status)
            if not status:
                # Startup requests may arrive before the first controller step
                # publishes a complete status object. Keep receiving and wait
                # for the next heartbeat instead of emitting an invalid packet.
                continue
            try:
                self.socket.sendto(self.codec.encode_status(status), peer)
            except (OSError, ValueError) as error:
                self.stats["status_send_errors"] += 1
                self.error = f"operator status send failed: {error}"
                return

    def poll(self) -> list[OperatorRequest]:
        if self.error:
            raise RuntimeError(self.error)
        with self._lock:
            batch = list(self._pending)
            self._pending.clear()
        return batch

    def publish_status(self, status: dict) -> None:
        with self._lock:
            self._status = dict(status)

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(1.0)
            if self._thread.is_alive():
                raise RuntimeError("operator receiver did not stop within 1 second")
        self.socket.close()
