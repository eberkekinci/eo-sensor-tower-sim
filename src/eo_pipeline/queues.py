'Bounded, nonblocking hand-off primitives between the simulation loop and consumers.'

from __future__ import annotations

import threading
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Final, Generic, TypeVar

T = TypeVar("T")

#: Only one overflow policy is implemented. It is named rather than assumed so a
#: configuration asking for anything else fails loudly instead of silently
#: getting drop-oldest behaviour it did not request.
POLICY_DROP_OLDEST: Final = "drop_oldest"
SUPPORTED_POLICIES: Final = (POLICY_DROP_OLDEST,)


class QueueClosed(RuntimeError):
    """Raised when publishing to a queue that has already been closed."""


class Policy(str, Enum):
    DROP_OLDEST = POLICY_DROP_OLDEST


@dataclass
class QueueStats:
    """Per-stream counters. Read-only snapshot; see `BoundedSampleQueue.stats`."""

    stream: str
    capacity: int
    published: int = 0
    delivered: int = 0
    dropped_oldest: int = 0
    high_water_mark: int = 0
    depth: int = 0
    last_dropped_seq: int | None = None
    first_dropped_seq: int | None = None

    @property
    def drop_fraction(self) -> float:
        return 0.0 if self.published == 0 else self.dropped_oldest / self.published

    def summary(self) -> str:
        return (
            f"{self.stream}: published={self.published} delivered={self.delivered} "
            f"dropped={self.dropped_oldest} ({100 * self.drop_fraction:.2f}%) "
            f"depth={self.depth}/{self.capacity} high_water={self.high_water_mark}"
        )


class BoundedSampleQueue(Generic[T]):
    """Fixed-capacity single-producer/single-consumer queue with drop-oldest overflow."""

    def __init__(self, stream: str, capacity: int, policy: str = POLICY_DROP_OLDEST) -> None:
        if capacity <= 0:
            raise ValueError(f"{stream}: queue capacity must be positive (got {capacity}).")
        if policy not in SUPPORTED_POLICIES:
            raise ValueError(
                f"{stream}: unsupported queue policy {policy!r}; "
                f"supported: {', '.join(SUPPORTED_POLICIES)}."
            )
        self.stream = stream
        self.capacity = capacity
        self.policy = policy
        # A plain list used as a ring is not clearer than a deque here, and deque
        # gives O(1) at both ends. maxlen is deliberately NOT used: silently
        # evicting on append would lose the count of what was dropped.
        self._items: list[T] = []
        self._closed = False
        self._condition = threading.Condition(threading.Lock())
        self._published = 0
        self._delivered = 0
        self._dropped = 0
        self._high_water = 0
        self._first_dropped_seq: int | None = None
        self._last_dropped_seq: int | None = None

    # -- producer side (simulation loop) ------------------------------------
    def publish(self, item: T) -> bool:
        """Admit one sample. Returns False if admitting it dropped an older one.

        Called from the simulation loop. Never waits for space and never waits
        for a consumer.
        """
        dropped_seq: int | None = None
        with self._condition:
            if self._closed:
                raise QueueClosed(f"{self.stream}: publish after close.")
            if len(self._items) >= self.capacity:
                evicted = self._items.pop(0)
                self._dropped += 1
                dropped_seq = _sequence_of(evicted)
                if self._first_dropped_seq is None:
                    self._first_dropped_seq = dropped_seq
                self._last_dropped_seq = dropped_seq
            self._items.append(item)
            self._published += 1
            if len(self._items) > self._high_water:
                self._high_water = len(self._items)
            self._condition.notify()
        return dropped_seq is None

    # -- consumer side -------------------------------------------------------
    def take(self, timeout_s: float | None = None) -> T | None:
        """Pop the oldest sample, waiting up to `timeout_s`.

        Returns None on timeout, and None once the queue is closed and drained.
        Only consumers call this; the simulation loop never does.
        """
        with self._condition:
            if not self._items and not self._closed:
                self._condition.wait(timeout_s)
            if not self._items:
                return None
            item = self._items.pop(0)
            self._delivered += 1
            return item

    def drain(self) -> list[T]:
        """Remove and return everything currently queued, without waiting."""
        with self._condition:
            items, self._items = self._items, []
            self._delivered += len(items)
            return items

    def close(self) -> None:
        """Close the queue and wake every waiting consumer. Idempotent."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()

    @property
    def closed(self) -> bool:
        with self._condition:
            return self._closed

    def __len__(self) -> int:
        with self._condition:
            return len(self._items)

    @property
    def stats(self) -> QueueStats:
        with self._condition:
            return QueueStats(
                stream=self.stream,
                capacity=self.capacity,
                published=self._published,
                delivered=self._delivered,
                dropped_oldest=self._dropped,
                high_water_mark=self._high_water,
                depth=len(self._items),
                first_dropped_seq=self._first_dropped_seq,
                last_dropped_seq=self._last_dropped_seq,
            )


@dataclass
class SlotStats:
    """Counters for one latest-value slot."""

    name: str
    offered: int = 0
    superseded: int = 0
    taken: int = 0

    def summary(self) -> str:
        return (
            f"{self.name}: offered={self.offered} superseded={self.superseded} "
            f"taken={self.taken}"
        )


class LatestValueSlot(Generic[T]):
    'Single-slot latest-valid-wins store. No backlog exists, so none can be replayed.'

    def __init__(self, name: str) -> None:
        self.name = name
        self._lock = threading.Lock()
        self._value: T | None = None
        self._unread = False
        self._offered = 0
        self._superseded = 0
        self._taken = 0

    def offer(self, value: T) -> bool:
        """Store `value`, replacing any current one. Returns False if it superseded an unread value."""
        with self._lock:
            superseded = self._unread
            if superseded:
                self._superseded += 1
            self._value = value
            self._unread = True
            self._offered += 1
            return not superseded

    def peek(self) -> T | None:
        """Return the current value without clearing it. Marks it read."""
        with self._lock:
            if self._value is not None:
                self._unread = False
                self._taken += 1
            return self._value

    def clear(self) -> None:
        with self._lock:
            self._value = None
            self._unread = False

    @property
    def stats(self) -> SlotStats:
        with self._lock:
            return SlotStats(self.name, self._offered, self._superseded, self._taken)


def _sequence_of(item: Any) -> int | None:
    """Best-effort sequence number of a dropped sample, for the drop diagnostic.

    Every acquisition sample carries `meta.seq`; anything else (a test double, a
    plain value) simply has no sequence to report and yields None.
    """
    meta = getattr(item, "meta", None)
    seq = getattr(meta, "seq", None)
    return seq if isinstance(seq, int) else None
