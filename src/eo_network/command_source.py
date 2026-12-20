'Inbound movement commands from the network, into the EO safety layer.'

from __future__ import annotations

import threading
from collections import Counter, deque
from dataclasses import dataclass, field
from typing import Final

from eo_acquisition.diagnostics import DiagnosticLog
from eo_gimbal_control.commands import (
    CenterCommand,
    Command,
    FovCommand,
    MovementCommand,
    StopCommand,
)

from . import protocol as proto
from . import wire
from .backends import BackendError, DatagramReceiver

EVENT_COMMAND_REJECTED: Final = "network_command_rejected"
EVENT_RECEIVER_ERROR: Final = "network_receiver_error"
EVENT_COMMAND_OVERFLOW: Final = "network_command_overflow"



@dataclass
class CommandReceiverStats:
    """Counters for the inbound channel. Every refusal is counted by reason."""

    datagrams: int = 0
    accepted: int = 0
    ignored: int = 0
    malformed: int = 0
    dropped_overflow: int = 0
    receiver_errors: int = 0
    reasons: Counter = field(default_factory=Counter)

    def summary(self) -> str:
        reasons = ", ".join(f"{name}={count}" for name, count in sorted(self.reasons.items()))
        return (
            f"datagrams={self.datagrams} accepted={self.accepted} ignored={self.ignored} "
            f"malformed={self.malformed} "
            f"dropped_overflow={self.dropped_overflow} receiver_errors={self.receiver_errors}"
            + (f" [{reasons}]" if reasons else "")
        )


class NetworkCommandSource:
    'A EO `CommandSource` fed by the network.'

    def __init__(self, receiver: DatagramReceiver, diagnostics: DiagnosticLog,
                 queue_capacity: int = 64, validate_crc: bool = True,
                 max_commands_per_step: int = 32,
                 command_protocol: proto.CommandProtocol | None = None,
                 stream: str = "command_channel") -> None:
        if queue_capacity < 1:
            raise ValueError("queue_capacity must be at least 1.")
        self.receiver = receiver
        #: Diagnostics stream name; a copied tower's is prefixed (tower_b/command_channel).
        self.stream = stream
        self.diagnostics = diagnostics
        self.validate_crc = validate_crc
        if command_protocol is None:
            from .protocols.eot1 import Eot1CommandProtocol
            command_protocol = Eot1CommandProtocol(verify_crc=validate_crc)
        self.protocol = command_protocol
        self.max_commands_per_step = max_commands_per_step
        # Bounded and drop-oldest, like every other buffer in this project. A
        # flooding sender therefore costs bounded memory and a counted drop,
        # never unbounded growth. `deque(maxlen=...)` discards from the left
        # automatically, which is the drop-oldest policy.
        self._pending: deque[proto.CommandRequest] = deque(maxlen=queue_capacity)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.stats = CommandReceiverStats()

    # -- receiver thread -----------------------------------------------------
    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("network command source already started.")
        self._thread = threading.Thread(target=self._run, name="network:commands",
                                        daemon=False)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                datagram = self.receiver.receive()
            except BackendError as error:
                # Never kill the thread on a transport error: count it, record
                # it, and keep serving. A dead command thread is indistinguishable
                # from a silent sender, and the difference matters for safety.
                with self._lock:
                    self.stats.receiver_errors += 1
                self.diagnostics.record(0.0, self.stream, EVENT_RECEIVER_ERROR, str(error))
                continue
            if datagram is None:
                continue                      # timeout; re-check the stop flag
            self._admit(datagram)

    def _admit(self, datagram: bytes) -> None:
        try:
            request = self.protocol.decode(datagram)
        except proto.ProtocolError as error:
            with self._lock:
                self.stats.datagrams += 1
                self.stats.malformed += 1
                self.stats.reasons[error.reason] += 1
            self.diagnostics.record(0.0, self.stream, EVENT_COMMAND_REJECTED,
                                    f"{error.reason}: {error.detail}")
            return
        except Exception as error:
            # A protocol is integrator-supplied code. A bug in it must degrade to
            # a counted refusal on this datagram, never kill the receiver thread
            # or disappear without diagnostic context.
            with self._lock:
                self.stats.datagrams += 1
                self.stats.malformed += 1
                self.stats.reasons["protocol_exception"] += 1
            self.diagnostics.record(
                0.0, self.stream, EVENT_COMMAND_REJECTED,
                f"protocol_exception: {proto.describe(self.protocol)} raised "
                f"{type(error).__name__}: {error}")
            return
        if request is None:
            # The protocol recognised the datagram and chose not to act on it.
            with self._lock:
                self.stats.datagrams += 1
                self.stats.ignored += 1
            return
        overflowed = 0
        with self._lock:
            self.stats.datagrams += 1
            # `deque(maxlen=...)` discards from the LEFT when full, which is the
            # drop-oldest policy every other buffer in this project uses.
            if len(self._pending) == self._pending.maxlen:
                self.stats.dropped_overflow += 1
                overflowed = self.stats.dropped_overflow
            self._pending.append(request)
        # Recorded outside the lock, and only on the FIRST overflow, so a
        # flooding sender cannot turn this into unbounded logging on the
        # receiver thread.
        if overflowed == 1:
            self.diagnostics.record(
                0.0, self.stream, EVENT_COMMAND_OVERFLOW,
                f"inbound queue full at {self._pending.maxlen}; dropping oldest. The "
                f"simulation loop drains this each step, so this means the sender is "
                f"emitting faster than the step rate.")

    # -- simulation loop -----------------------------------------------------
    def poll(self, now_s: float) -> list[Command]:
        """Drain pending commands, stamped with the current simulation time.

        Runs on the simulation loop. Bounded work: at most
        `max_commands_per_step` conversions, no socket, no lock contention
        beyond one short critical section.
        """
        with self._lock:
            batch = [self._pending.popleft()
                     for _ in range(min(len(self._pending), self.max_commands_per_step))]
            self.stats.accepted += len(batch)
        return [self._to_command(request, now_s) for request in batch]

    def _to_command(self, request: proto.CommandRequest, now_s: float) -> Command:
        'Map one decoded request onto its EO message.'
        if request.kind == proto.COMMAND_MOVE:
            return MovementCommand(now_s, request.seq, request.pan_rate_rad_s,
                                   request.tilt_rate_rad_s)
        if request.kind == proto.COMMAND_STOP:
            return StopCommand(now_s, request.seq)
        if request.kind == proto.COMMAND_CENTER:
            return CenterCommand(now_s, request.seq)
        if request.kind == proto.COMMAND_FOV:
            return FovCommand(now_s, request.seq, request.camera_id, request.fov_rad)
        raise AssertionError(f"unhandled command kind {request.kind!r}")  # pragma: no cover

    # -- shutdown ------------------------------------------------------------
    def stop(self, timeout_s: float = 2.0) -> bool:
        """Stop the receiver thread and close the socket. False if the join timed out."""
        self._stop.set()
        thread, self._thread = self._thread, None
        joined = True
        if thread is not None:
            # The receive timeout bounds this: the thread wakes at least that
            # often, so no socket has to be closed underneath a blocked call.
            thread.join(timeout_s)
            joined = not thread.is_alive()
        self.receiver.close()
        return joined

    @property
    def pending(self) -> int:
        with self._lock:
            return len(self._pending)


def encode_command_datagram(kind: wire.CommandKind, seq: int, sim_time_ns: int = 0,
                            rtp_timestamp: int = 0, *, pan_rate_rad_s: float = 0.0,
                            tilt_rate_rad_s: float = 0.0, camera_id: int = 0,
                            fov_rad: float = 0.0) -> bytes:
    'Build one command datagram. Used by the test sender and the CLI tool.'
    return wire.encode(
        wire.MessageType.COMMAND, seq, sim_time_ns, rtp_timestamp,
        wire.encode_command(kind, pan_rate_rad_s=pan_rate_rad_s,
                            tilt_rate_rad_s=tilt_rate_rad_s, camera_id=camera_id,
                            fov_rad=fov_rad),
    )
