"""The measurement tracker's EOM2 loop as an object the station's main loop can drive.

The semantics are those of `tracker/measurement_app.py`, which keeps its loop in
one function and so cannot be imported:

* every matched selected-camera frame produces one EOM2 measurement;
* while idle the frame's metadata is still reported, as an invalid measurement
  whose centre is a placeholder, never a selected target;
* clearing sends an invalidation that refers to the last matched frame, never a
  fabricated capture;
* stale selected video or metadata clears an active track.

Appearance tracking stays in the unchanged `tracker.opencv_tracker`; the station
passes a factory, so this module needs no OpenCV.
"""
from __future__ import annotations

import time
from dataclasses import replace
from typing import Any, Callable, Protocol


class AcquisitionError(ValueError):
    """The appearance tracker refused the acquisition box."""


class _Box(Protocol):
    x: float
    y: float
    width: float
    height: float

    @property
    def center(self) -> tuple[float, float]: ...


class _Tracker(Protocol):
    def update(self, image: Any) -> _Box | None: ...


TrackerFactory = Callable[[str, Any, tuple[int, int, int, int]], _Tracker]


class MeasurementSession:
    def __init__(self, producer: Any, send: Callable[[Any], bool], tracker_factory: TrackerFactory,
                 *, width_px: int, height_px: int, stale_timeout_s: float,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._producer, self._send, self._factory = producer, send, tracker_factory
        self._centre = (width_px / 2, height_px / 2)
        self._stale_s, self._clock = stale_timeout_s, clock
        self._tracker: _Tracker | None = None
        self._pending: tuple[int, int, tuple[float, float] | None] | None = None
        self._last = None
        # Restart-safe packet sequence; capture timestamps remain simulation time.
        self.seq = time.monotonic_ns()
        self.last_frame_wall = self.last_match_wall = clock()
        self.box: tuple[float, float, float, float] | None = None
        self.state, self.reason = "IDLE", "startup"
        self.sim_time_ns: int | None = None
        # Each camera's live horizontal FOV from its latest matched metadata.
        self.fov_rad: dict[int, float] = {}
        self.counters = {"measurements": 0, "feedforward_valid": 0, "invalidations": 0,
                         "send_dropped": 0, "acquisitions": 0, "losses": 0}

    @property
    def tracking(self) -> bool:
        return self._tracker is not None

    def _emit(self, measurement: Any) -> None:
        if not self._send(measurement):
            self.counters["send_dropped"] += 1

    def acquire(self, image: Any, box: tuple[int, int, int, int], algorithm: str) -> None:
        """Start tracking `box` in `image`; raises AcquisitionError and leaves the track LOST."""
        self.clear("reacquire")
        try:
            tracker = self._factory(algorithm, image, box)
        except AcquisitionError:
            self.clear("acquisition_failed", "LOST")
            raise
        self._tracker = tracker
        self.box = tuple(float(value) for value in box)
        self.state, self.reason = "TRACKING", "operator_acquire"
        self.last_frame_wall = self.last_match_wall = self._clock()
        self.counters["acquisitions"] += 1

    def clear(self, reason: str, state: str = "IDLE") -> None:
        self._tracker, self._pending, self.box = None, None, None
        self._producer.reset()
        if self._last is not None:
            self.seq += 1
            self._emit(replace(self._last, seq=self.seq, tracking_valid=False, feedforward_valid=False,
                               speed_feedforward_x=0., speed_feedforward_y=0.))
            self.counters["invalidations"] += 1
        self.state, self.reason = state, reason

    def reset_feedforward(self) -> None:
        """A gyro mode change restarts feedforward without dropping the track."""
        self._producer.reset()

    def on_selected_frame(self, camera_id: int, rtp_timestamp: int, image: Any) -> None:
        self.last_frame_wall = self._clock()
        if self._tracker is not None:
            box = self._tracker.update(image)
            if box is None:
                self.clear("tracking_lost", "LOST")
                self.counters["losses"] += 1
            else:
                self.box = (box.x, box.y, box.width, box.height)
                self._pending = (camera_id, rtp_timestamp, box.center)
        if self._tracker is None:
            self._pending = (camera_id, rtp_timestamp, None)

    def match(self, metadata: Any, samples: Callable[[], Any], gyro_enabled: bool) -> bool:
        """Send the pending frame's measurement once its metadata has arrived."""
        if self._pending is None:
            return False
        camera_id, rtp_timestamp, centre = self._pending
        meta = metadata.get(camera_id, rtp_timestamp)
        if meta is None:
            return False
        self.seq += 1
        measurement = self._producer.measure(self.seq, meta, centre or self._centre, samples(), gyro_enabled)
        if centre is None:
            measurement = replace(measurement, tracking_valid=False, feedforward_valid=False,
                                  speed_feedforward_x=0., speed_feedforward_y=0.)
            self._producer.reset()
        self._emit(measurement)
        self._last = measurement
        self._pending = None
        self.sim_time_ns = meta.sim_time_ns
        self.fov_rad[camera_id] = meta.horizontal_fov_rad
        self.last_match_wall = self._clock()
        self.counters["measurements"] += 1
        self.counters["feedforward_valid"] += int(measurement.feedforward_valid)
        return True

    def check_stale(self) -> None:
        if self._tracker is None:
            return
        now = self._clock()
        if now - self.last_frame_wall > self._stale_s:
            self.clear("selected_video_stale", "LOST")
        elif now - self.last_match_wall > self._stale_s:
            self.clear("camera_metadata_stale", "LOST")
