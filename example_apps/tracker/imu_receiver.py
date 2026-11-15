"""Bounded payload-IMU reception and simulation-time gyro propagation."""
from __future__ import annotations

import socket
import sys
import threading
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from eo_network import wire  # noqa: E402

from .config import TrackerConfig


@dataclass(frozen=True)
class GyroSample:
    seq: int
    sim_time_ns: int
    angular_rate_rad_s: tuple[float, float, float]


@dataclass(frozen=True)
class GyroPropagation:
    valid: bool
    reason: str
    imu_seq: int | None = None
    sim_time_ns: int | None = None
    delta_pan_rad: float = 0.0
    delta_tilt_rad: float = 0.0


class PayloadImuReceiver:
    """Receive only payload IMU and retain a fixed-capacity recent window."""

    def __init__(self, config: TrackerConfig, socket_factory=socket.socket) -> None:
        self.config = config
        self._socket = socket_factory(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self._socket.bind((config.payload_imu_host, config.payload_imu_port))
        self._socket.settimeout(0.1)
        self._samples: deque[GyroSample] = deque(maxlen=config.gyro_buffer_capacity)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.received = 0
        self.malformed = 0
        self.sequence_gaps = 0
        self.dropped_oldest = 0
        self.fatal_error: str | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="tracker:payload-imu", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        last_seq: int | None = None
        try:
            while not self._stop.is_set():
                try:
                    datagram = self._socket.recv(1024)
                except socket.timeout:
                    continue
                except OSError:
                    if self._stop.is_set():
                        return
                    raise
                try:
                    header, payload = wire.decode(datagram)
                    if header.message_type is not wire.MessageType.PAYLOAD_IMU:
                        raise wire.WireError("wrong_message_type", header.message_type.name)
                    decoded = wire.decode_imu(payload)
                except wire.WireError:
                    with self._lock: self.malformed += 1
                    continue
                sample = GyroSample(header.seq, header.sim_time_ns, decoded["angular_rate_rad_s"])
                with self._lock:
                    if last_seq is not None and header.seq > last_seq + 1:
                        self.sequence_gaps += header.seq - last_seq - 1
                    if len(self._samples) == self._samples.maxlen:
                        self.dropped_oldest += 1
                    self._samples.append(sample)
                    self.received += 1
                    last_seq = header.seq
        except Exception as error:
            with self._lock:
                self.fatal_error = f"{type(error).__name__}: {error}"

    def snapshot(self) -> list[GyroSample]:
        with self._lock:
            return list(self._samples)

    def propagation_since(self, frame_sim_time_ns: int) -> GyroPropagation:
        """Integrate a contiguous gyro interval after one visual measurement."""
        with self._lock:
            samples = list(self._samples)
        baseline_index = None
        for index, sample in enumerate(samples):
            if sample.sim_time_ns <= frame_sim_time_ns:
                baseline_index = index
            else:
                break
        if baseline_index is None:
            return GyroPropagation(False, "missing_baseline")
        horizon_ns = round(self.config.gyro_max_horizon_s * 1_000_000_000)
        candidates = [samples[baseline_index]]
        for sample in samples[baseline_index + 1:]:
            if sample.sim_time_ns > frame_sim_time_ns + horizon_ns:
                break
            candidates.append(sample)
        if len(candidates) < 2:
            return GyroPropagation(False, "no_new_sample")
        gap_limit_ns = round(self.config.gyro_max_sample_gap_s * 1_000_000_000)
        pan_integral = 0.0
        tilt_integral = 0.0
        previous = candidates[0]
        for sample in candidates[1:]:
            interval_start_ns = max(previous.sim_time_ns, frame_sim_time_ns)
            dt_ns = sample.sim_time_ns - interval_start_ns
            raw_gap_ns = sample.sim_time_ns - previous.sim_time_ns
            if sample.seq != previous.seq + 1:
                return GyroPropagation(False, "sequence_gap")
            if raw_gap_ns <= 0 or raw_gap_ns > gap_limit_ns:
                return GyroPropagation(False, "timestamp_gap")
            if dt_ns > 0:
                dt_s = dt_ns / 1_000_000_000
                pan_rate = (previous.angular_rate_rad_s[self.config.gyro_pan_axis]
                            + sample.angular_rate_rad_s[self.config.gyro_pan_axis]) / 2
                tilt_rate = (previous.angular_rate_rad_s[self.config.gyro_tilt_axis]
                             + sample.angular_rate_rad_s[self.config.gyro_tilt_axis]) / 2
                pan_integral += self.config.gyro_pan_sign * pan_rate * dt_s
                tilt_integral += self.config.gyro_tilt_sign * tilt_rate * dt_s
            previous = sample
        return GyroPropagation(
            True, "ok", previous.seq, previous.sim_time_ns,
            pan_integral, tilt_integral,
        )

    def diagnostics(self) -> dict[str, int | str | None]:
        with self._lock:
            latest = self._samples[-1] if self._samples else None
            return {
                "received": self.received, "malformed": self.malformed,
                "sequence_gaps": self.sequence_gaps,
                "dropped_oldest": self.dropped_oldest,
                "latest_seq": latest.seq if latest else None,
                "fatal_error": self.fatal_error,
            }

    def close(self) -> None:
        self._stop.set()
        self._socket.close()
        if self._thread:
            self._thread.join(0.3)
