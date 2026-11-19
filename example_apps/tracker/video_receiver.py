"""GIL-released native RFC 4175 reception with a capacity-one latest-frame slot."""
from __future__ import annotations

import ctypes
from collections import deque
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from eo_runtime.host import wrong_platform_library

from .config import CameraConfig, TrackerConfig

_OK, _TIMEOUT = 0, -8


class VideoReceiverError(RuntimeError):
    pass


class _Config(ctypes.Structure):
    _fields_ = [("bind_host", ctypes.c_char_p), ("port", ctypes.c_uint16),
        ("width", ctypes.c_uint16), ("height", ctypes.c_uint16),
        ("fps_numerator", ctypes.c_uint32), ("fps_denominator", ctypes.c_uint32),
        ("rtp_clock_rate", ctypes.c_uint32), ("payload_type", ctypes.c_uint8),
        ("expected_ssrc", ctypes.c_uint32), ("receive_buffer_bytes", ctypes.c_uint32),
        ("receive_timeout_ms", ctypes.c_uint32), ("reorder_window_packets", ctypes.c_uint32),
        ("max_in_progress_frames", ctypes.c_uint32),
        ("incomplete_frame_timeout_ms", ctypes.c_uint32)]


class _Stats(ctypes.Structure):
    _fields_ = [
        ("udp_packets", ctypes.c_uint64), ("udp_bytes", ctypes.c_uint64),
        ("udp_errors", ctypes.c_uint64), ("packets_accepted", ctypes.c_uint64),
        ("malformed_packets", ctypes.c_uint64),
        ("unexpected_payload_type_packets", ctypes.c_uint64),
        ("unexpected_ssrc_packets", ctypes.c_uint64),
        ("duplicate_packets", ctypes.c_uint64), ("reordered_packets", ctypes.c_uint64),
        ("lost_packets", ctypes.c_uint64), ("stale_packets", ctypes.c_uint64),
        ("frames_complete", ctypes.c_uint64), ("frames_incomplete", ctypes.c_uint64),
        ("frames_dropped", ctypes.c_uint64), ("frames_expired", ctypes.c_uint64),
        ("frames_evicted", ctypes.c_uint64),
    ]


@dataclass(frozen=True)
class VideoFrame:
    camera_id: int
    rtp_timestamp: int
    complete: bool
    yuyv: np.ndarray


class LatestFrameSlot:
    """Capacity-one, drop-oldest storage: rendering never accumulates latency."""
    def __init__(self) -> None:
        self._lock, self._frame = threading.Lock(), None
        self.replacements = 0

    def put(self, frame: VideoFrame) -> None:
        with self._lock:
            if self._frame is not None:
                self.replacements += 1
            self._frame = frame

    def take(self) -> VideoFrame | None:
        with self._lock:
            frame, self._frame = self._frame, None
            return frame


class VideoReceiverWorker:
    """One thread and one bridge handle per camera; no Python RTP packet loop."""
    def __init__(
        self,
        camera: CameraConfig,
        config: TrackerConfig,
        *,
        arrival_history_capacity: int = 0,
    ) -> None:
        if arrival_history_capacity < 0:
            raise ValueError("arrival_history_capacity must not be negative")
        mismatch = wrong_platform_library(config.library_path)
        if mismatch:
            raise VideoReceiverError(mismatch)
        if not config.library_path.exists():
            raise VideoReceiverError(f"native bridge missing: {config.library_path}; run python scripts/build.py")
        self.camera, self.config, self.slot = camera, config, LatestFrameSlot()
        self._library = ctypes.CDLL(str(config.library_path))  # CDLL releases the GIL.
        self._library.eo_rtp_video_receiver_create.argtypes = [ctypes.POINTER(_Config), ctypes.POINTER(ctypes.c_int)]
        self._library.eo_rtp_video_receiver_create.restype = ctypes.c_void_p
        self._library.eo_rtp_video_receiver_receive_frame.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t), ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_uint8)]
        self._library.eo_rtp_video_receiver_receive_frame.restype = ctypes.c_int
        self._library.eo_rtp_video_receiver_get_stats.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Stats)]
        self._library.eo_rtp_video_receiver_get_stats.restype = ctypes.c_int
        self._library.eo_rtp_video_receiver_destroy.argtypes = [ctypes.c_void_p]
        self._library.eo_rtp_video_receiver_destroy.restype = None
        raw = _Config(camera.host.encode(), camera.port, config.width_px, config.height_px,
                      config.camera_fps_numerator, config.camera_fps_denominator,
                      90000, config.payload_type, camera.ssrc, config.receive_buffer_bytes,
                      config.receive_timeout_ms, 256, 2, 100)
        status = ctypes.c_int()
        self._handle = self._library.eo_rtp_video_receiver_create(ctypes.byref(raw), ctypes.byref(status))
        if not self._handle:
            raise VideoReceiverError(f"could not open {camera.name} receiver (status {status.value}).")
        self._stop, self._thread = threading.Event(), None
        self.failures = 0
        self.last_frame_wall_ns: int | None = None
        self.fatal_error: str | None = None
        self._stats = _Stats()
        self._state_lock = threading.Lock()
        self._arrival_history: deque[tuple[int, int, bool]] = deque(
            maxlen=arrival_history_capacity)

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name=f"tracker:{self.camera.name}", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        buffer = ctypes.create_string_buffer(self.config.width_px * self.config.height_px * 2)
        try:
            while not self._stop.is_set():
                written, timestamp, complete = ctypes.c_size_t(), ctypes.c_uint32(), ctypes.c_uint8()
                status = self._library.eo_rtp_video_receiver_receive_frame(self._handle, buffer, len(buffer), ctypes.byref(written), ctypes.byref(timestamp), ctypes.byref(complete))
                if status == _TIMEOUT:
                    continue
                if status != _OK or written.value != len(buffer):
                    with self._state_lock: self.failures += 1
                    continue
                pixels = np.frombuffer(buffer.raw, dtype=np.uint8).reshape(self.config.height_px, self.config.width_px, 2).copy()
                self.slot.put(VideoFrame(self.camera.camera_id, timestamp.value, bool(complete.value), pixels))
                stats = _Stats()
                self._library.eo_rtp_video_receiver_get_stats(self._handle, ctypes.byref(stats))
                with self._state_lock:
                    self.last_frame_wall_ns = time.monotonic_ns()
                    if self._arrival_history.maxlen:
                        self._arrival_history.append(
                            (self.last_frame_wall_ns, timestamp.value, bool(complete.value)))
                    self._stats = stats
        except Exception as error:
            with self._state_lock:
                self.fatal_error = f"{type(error).__name__}: {error}"

    def diagnostics(self) -> dict[str, int | str | None]:
        with self._state_lock:
            stats = {name: int(getattr(self._stats, name)) for name, _ in _Stats._fields_}
            return {
                **stats, "failures": self.failures,
                "latest_frame_replacements": self.slot.replacements,
                "last_frame_wall_ns": self.last_frame_wall_ns,
                "fatal_error": self.fatal_error,
            }

    def arrival_history(self) -> tuple[tuple[int, int, bool], ...]:
        """Return optional ``(wall_ns, RTP timestamp, complete)`` frame history."""
        with self._state_lock:
            return tuple(self._arrival_history)

    def close(self) -> None:
        self._stop.set()
        if self._thread: self._thread.join(self.config.receive_timeout_ms / 1000 + 1)
        if self._handle:
            self._library.eo_rtp_video_receiver_destroy(self._handle)
            self._handle = None
