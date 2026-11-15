"""Explicit CSRT/KCF construction and validated per-frame tracking results."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np


class TrackerUnavailableError(RuntimeError): pass
class TrackerBoxError(ValueError): pass

@dataclass(frozen=True)
class TrackingBox:
    x: float; y: float; width: float; height: float
    @property
    def center(self) -> tuple[float,float]: return self.x+self.width/2, self.y+self.height/2

class OpenCvTracker:
    def __init__(self, algorithm: str, min_size_px: int, max_fraction: float) -> None:
        self.algorithm, self.min_size_px, self.max_fraction = algorithm.lower(), min_size_px, max_fraction
        self._tracker: Any | None = None

    def initialize(self, image: np.ndarray, box: TrackingBox) -> None:
        self._validate(box, image.shape[1], image.shape[0])
        self._tracker = self._create()
        # OpenCV 5's Python binding no longer coerces float coordinates for
        # Tracker.init(), while Tracker.update() still returns floats. The
        # tracker operates on pixel rectangles, so make the conversion at this
        # boundary rather than letting version-specific overload resolution
        # crash the application.
        rectangle = tuple(round(value) for value in (box.x, box.y, box.width, box.height))
        try:
            result = self._tracker.init(image, rectangle)
        except cv2.error as error:
            raise TrackerBoxError(
                f"OpenCV {self.algorithm.upper()} could not initialize the acquisition box: {error}") from error
        if result is False: raise TrackerBoxError(f"OpenCV {self.algorithm.upper()} refused the acquisition box.")

    def update(self, image: np.ndarray) -> TrackingBox | None:
        if self._tracker is None: return None
        ok, raw = self._tracker.update(image)
        if not ok: return None
        box=TrackingBox(*map(float,raw))
        try: self._validate(box,image.shape[1],image.shape[0])
        except TrackerBoxError: return None
        return box

    def _create(self) -> Any:
        suffix=self.algorithm.upper()
        for namespace in (cv2, getattr(cv2,"legacy",None)):
            factory=getattr(namespace,f"Tracker{suffix}_create",None) if namespace is not None else None
            if factory: return factory()
        raise TrackerUnavailableError(
            f"OpenCV {suffix} is unavailable. Install opencv-contrib-python; no silent fallback is used.")

    def _validate(self, box: TrackingBox, width: int, height: int) -> None:
        values=(box.x,box.y,box.width,box.height)
        if not all(math.isfinite(value) for value in values): raise TrackerBoxError("tracker box is non-finite.")
        if box.width < self.min_size_px or box.height < self.min_size_px: raise TrackerBoxError("tracker box is too small.")
        if box.width > width*self.max_fraction or box.height > height*self.max_fraction: raise TrackerBoxError("tracker box is implausibly large.")
        allowance=max(box.width,box.height)*.1
        if box.x < -allowance or box.y < -allowance or box.x+box.width > width+allowance or box.y+box.height > height+allowance:
            raise TrackerBoxError("tracker box lies outside the image.")
