"""Bounded telemetry receivers that decode with the simulator's configured codec.

The station never hard-codes a byte layout: it loads the telemetry protocol
named in config/network.yaml (`network.protocol`, or EO_NETWORK_PROTOCOL as the
simulator honours it) and uses that protocol's `decode`. A custom codec that
changes a message therefore changes it for both peers. One thread per channel
keeps only the latest record.
"""
from __future__ import annotations

import os
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import yaml

from eo_network.config import COPIED_VEHICLE_STREAMS, TOWER_TELEMETRY_STREAMS, telemetry_entries
from eo_network.protocol import (
    ProtocolError, TelemetryRecord, load_telemetry_protocol, telemetry_decoder,
)

# Sequence numbers this far behind the latest record are reordering, not a restart.
REORDER_WINDOW = 64

Decoder = Callable[[bytes, str], "TelemetryRecord | None"]


@dataclass(frozen=True)
class TelemetryEndpoint:
    channel: str
    host: str
    port: int
    enabled: bool


@dataclass(frozen=True)
class Received:
    record: TelemetryRecord
    received_s: float           # local monotonic receive time, for freshness only


def load_telemetry_endpoint(root: Path, channel: str, port_shift: int = 0) -> TelemetryEndpoint:
    """One channel's endpoint and enable flag from config/network.yaml. A tower
    stream's port, and the copy of a copied vehicle stream (vehicle_imu,
    sensor_geometry), is shifted by `port_shift` (the watched tower's port block)."""
    network = yaml.safe_load((root / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    outbound = network["outbound"]
    entry = telemetry_entries(network)[channel]
    shift = port_shift if channel in (*TOWER_TELEMETRY_STREAMS, *COPIED_VEHICLE_STREAMS) else 0
    return TelemetryEndpoint(channel, str(outbound["host"]), int(entry["port"]) + shift,
                             bool(entry.get("enabled", True)))


def load_client_decoder(root: Path) -> tuple[str, Decoder]:
    """The configured telemetry protocol's decode; refuses a protocol without one."""
    network = yaml.safe_load((root / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    spec = os.environ.get("EO_NETWORK_PROTOCOL", "").strip() or str(network["protocol"])
    return spec, telemetry_decoder(load_telemetry_protocol(spec), spec)


class TelemetryReceiver:
    def __init__(self, endpoint: TelemetryEndpoint, decode: Decoder, kind: str, *,
                 clock: Callable[[], float] = time.monotonic, socket_factory=socket.socket) -> None:
        self.channel, self._decode, self._kind, self._clock = endpoint.channel, decode, kind, clock
        self._socket = socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind((endpoint.host, endpoint.port))
        except OSError:
            self._socket.close()
            raise
        self._socket.settimeout(0.1)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest: Received | None = None
        self.received = 0
        self.malformed = 0
        self.sequence_gaps = 0
        self.last_error: str | None = None
        self.fatal_error: str | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name=f"station:{self.channel}", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data = self._socket.recv(65535)
            except socket.timeout:
                continue
            except OSError as error:
                if not self._stop.is_set():
                    self.fatal_error = str(error)
                return
            self.ingest(data)

    def ingest(self, data: bytes) -> None:
        """Decode one datagram; anything that is not a valid record of this kind is counted."""
        try:
            record = self._decode(data, self.channel)
            if record is not None and record.kind != self._kind:
                raise ProtocolError("wrong_kind", f"{record.kind} on the {self.channel} channel")
        except ProtocolError as error:
            self._refuse(error.reason)
            return
        except Exception as error:  # a codec bug must not stop reception
            self._refuse(f"protocol_exception: {type(error).__name__}")
            return
        if record is None:
            return
        received = Received(record, self._clock())
        with self._lock:
            self.received += 1
            previous = self._latest.record if self._latest is not None else None
            if previous is not None and previous.seq - REORDER_WINDOW < record.seq <= previous.seq:
                return               # late or duplicate: never replace a newer record
            if previous is not None and record.seq > previous.seq + 1:
                self.sequence_gaps += 1
            # A larger step back is a restarted simulator; follow it.
            self._latest = received

    def _refuse(self, reason: str) -> None:
        with self._lock:
            self.malformed += 1
            self.last_error = reason

    def latest(self) -> Received | None:
        with self._lock:
            return self._latest

    def diagnostics(self) -> dict[str, Any]:
        with self._lock:
            return {"received": self.received, "malformed": self.malformed,
                    "sequence_gaps": self.sequence_gaps, "last_error": self.last_error,
                    "fatal_error": self.fatal_error}

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(0.5)
        self._socket.close()
