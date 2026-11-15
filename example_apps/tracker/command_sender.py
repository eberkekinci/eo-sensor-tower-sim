"""Bounded-lease EOT1 command heartbeat for the external tracker."""
from __future__ import annotations

import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from eo_network import wire  # noqa: E402
from eo_network.command_source import encode_command_datagram  # noqa: E402

from .config import TrackerConfig


@dataclass(frozen=True)
class CommandRecord:
    wall_monotonic_ns: int
    seq: int
    kind: wire.CommandKind
    pan_rate_rad_s: float
    tilt_rate_rad_s: float
    reason: str


class CommandSender:
    """Repeats only a fresh manual lease; expired motion immediately becomes STOP."""
    def __init__(self, config: TrackerConfig, socket_factory=socket.socket) -> None:
        self._config, self._socket = config, socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
        self._destination = (config.command_host, config.command_port)
        self._lock, self._wake, self._stop = threading.Lock(), threading.Event(), threading.Event()
        self._records_lock = threading.Lock()
        self._thread: threading.Thread | None = None
        # The simulation intentionally retains the last accepted sequence for
        # the whole run. A tracker restart must therefore join the same logical
        # command stream above that value. monotonic_ns remains monotonic across
        # process restarts on this host and fits the EOT1 uint64 sequence field.
        self._seq, self._pan, self._tilt, self._expires = time.monotonic_ns(), 0.0, 0.0, 0.0
        self._reason = "startup"
        self._filtered_pan, self._filtered_tilt, self._filter_time = 0.0, 0.0, time.monotonic()
        self._stopped = True
        self.records: deque[CommandRecord] = deque(maxlen=config.command_history_capacity)
        self.records_dropped = 0

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="tracker:command-heartbeat", daemon=True)
        self._thread.start()

    def manual(self, pan_rate_rad_s: float, tilt_rate_rad_s: float, reason: str) -> None:
        """Renew a nonzero manual lease; caller supplies the frozen frame signs."""
        with self._lock:
            self._pan, self._tilt = pan_rate_rad_s, tilt_rate_rad_s
            self._expires = time.monotonic() + self._config.manual_lease_s
            self._reason = reason
            self._stopped = False
        self._wake.set()

    def motion(self, pan_rate_rad_s: float, tilt_rate_rad_s: float, reason: str) -> None:
        """Renew a visual lease after configured smoothing and slew protection."""
        now=time.monotonic(); dt=max(0.0,now-self._filter_time); self._filter_time=now
        alpha=self._config.auto_smoothing_alpha
        desired_pan=alpha*pan_rate_rad_s+(1-alpha)*self._filtered_pan
        desired_tilt=alpha*tilt_rate_rad_s+(1-alpha)*self._filtered_tilt
        pan_delta=self._config.auto_pan_slew_rad_s2*dt; tilt_delta=self._config.auto_tilt_slew_rad_s2*dt
        self._filtered_pan += max(-pan_delta,min(pan_delta,desired_pan-self._filtered_pan))
        self._filtered_tilt += max(-tilt_delta,min(tilt_delta,desired_tilt-self._filtered_tilt))
        self.manual(self._filtered_pan,self._filtered_tilt,reason)

    def stop(self, reason: str) -> None:
        with self._lock:
            self._pan = self._tilt = self._expires = 0.0
            self._filtered_pan = self._filtered_tilt = 0.0
            self._stopped = True
        self._send(wire.CommandKind.STOP, 0.0, 0.0, reason)
        self._wake.set()

    def center(self) -> None:
        self.stop("center_requested")
        self._send(wire.CommandKind.CENTER, 0.0, 0.0, "center_requested")

    def _run(self) -> None:
        period = 1.0 / self._config.command_heartbeat_hz
        while not self._stop.is_set():
            with self._lock:
                active = not self._stopped and time.monotonic() < self._expires
                pan, tilt, reason = self._pan, self._tilt, self._reason
            if active:
                self._send(wire.CommandKind.MOVE, pan, tilt, reason)
            elif not self._stopped:
                self.stop("manual_lease_expired")
            self._wake.wait(period)
            self._wake.clear()

    def _send(self, kind: wire.CommandKind, pan: float, tilt: float, reason: str) -> None:
        with self._lock:
            self._seq += 1
            seq = self._seq
        data = encode_command_datagram(kind, seq, pan_rate_rad_s=pan, tilt_rate_rad_s=tilt)
        self._socket.sendto(data, self._destination)
        record = CommandRecord(time.monotonic_ns(), seq, kind, pan, tilt, reason)
        with self._records_lock:
            if len(self.records) == self.records.maxlen:
                self.records_dropped += 1
            self.records.append(record)

    def take_records(self) -> list[CommandRecord]:
        """Drain bounded command evidence for the asynchronous event logger."""
        with self._records_lock:
            records = list(self.records)
            self.records.clear()
        return records

    def close(self) -> None:
        self.stop("application_exit")
        self._stop.set(); self._wake.set()
        if self._thread: self._thread.join(1.0)
        self._socket.close()
