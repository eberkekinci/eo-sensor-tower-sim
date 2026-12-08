"""Single-camera operator view with a keyboard-sized acquisition box."""
from __future__ import annotations

import cv2
import numpy as np

from .config import TrackerConfig
from .opencv_tracker import TrackingBox
from .video_receiver import VideoFrame


def acquisition_box(width: int, height: int, size: int) -> tuple[int, int, int, int]:
    size = min(size, width, height)
    return ((width - size) // 2, (height - size) // 2, size, size)


class TrackerUi:
    """Display only the selected source while all three receivers stay live."""

    def __init__(self, config: TrackerConfig) -> None:
        self.config = config
        self.selected = config.selected_camera
        self.box_sizes = {
            camera.camera_id: config.acquisition_box_initial_px for camera in config.cameras
        }
        self.frames: dict[int, np.ndarray] = {}
        self.tracker_box: TrackingBox | None = None
        self.algorithm = config.tracker_type.upper()
        self.status = "MANUAL"
        self.gyro_enabled = config.gyro_initial_enabled
        self.window = "EO Tracker"
        self.needs_redraw = True
        cv2.namedWindow(self.window, cv2.WINDOW_GUI_NORMAL)

    def update(self, frame: VideoFrame) -> None:
        # Non-selected streams are still drained continuously by their receiver
        # threads, but converting an invisible view wastes host time.
        if frame.camera_id != self.selected:
            return
        if not frame.monochrome:
            image = cv2.cvtColor(frame.yuyv, cv2.COLOR_YUV2BGR_YUY2)
        else:
            image = cv2.cvtColor(frame.yuyv[:, :, 0], cv2.COLOR_GRAY2BGR)
        self.frames[frame.camera_id] = image
        self.needs_redraw = True

    def selected_image(self) -> np.ndarray | None:
        return self.frames.get(self.selected)

    def acquisition(self) -> tuple[int, int, int, int]:
        return acquisition_box(
            self.config.width_px, self.config.height_px, self.box_sizes[self.selected]
        )

    def set_tracker_box(self, box: TrackingBox | None) -> None:
        self.tracker_box = box
        self.needs_redraw = True

    def set_algorithm(self, algorithm: str) -> None:
        self.algorithm = algorithm.upper()
        self.needs_redraw = True

    def handle_key(self, key: int) -> tuple[bool, str | None]:
        if key in (27, ord("q")):
            return False, "quit"
        if key in (ord("1"), ord("2"), ord("3")):
            camera_id = int(chr(key))
            if camera_id not in self.box_sizes:       # not on this tower
                return True, "absent_camera"
            if camera_id != self.selected:
                self.selected = camera_id
                self.frames.pop(camera_id, None)
                self.tracker_box = None
                self.needs_redraw = True
                return True, "source_changed"
        if key == ord("l"):
            return True, "algorithm_changed"
        if key == ord("g"):
            return True, "gyro_changed"
        if key in (ord("+"), ord("=")):
            return True, self._resize_acquisition(+self.config.acquisition_box_key_step_px)
        if key == ord("-"):
            return True, self._resize_acquisition(-self.config.acquisition_box_key_step_px)
        return True, None

    def set_status(self, status: str) -> None:
        self.status = status.upper()
        self.needs_redraw = True

    def set_gyro_enabled(self, enabled: bool) -> None:
        self.gyro_enabled = enabled
        self.needs_redraw = True

    def _resize_acquisition(self, delta_px: int) -> str | None:
        old_size = self.box_sizes[self.selected]
        new_size = max(
            self.config.acquisition_box_min_px,
            min(
                self.config.acquisition_box_max_px,
                old_size + delta_px,
            ),
        )
        if new_size != old_size:
            self.box_sizes[self.selected] = new_size
            self.tracker_box = None
            self.needs_redraw = True
            return "box_changed"
        return None

    def show(self) -> None:
        image = self.frames.get(self.selected)
        if image is None:
            view = np.zeros((self.config.height_px, self.config.width_px, 3), np.uint8)
            cv2.putText(view, f"WAITING FOR CAMERA {self.selected}", (150, 260),
                        cv2.FONT_HERSHEY_SIMPLEX, .75, (180, 180, 180), 2)
        else:
            view = image.copy()

        height, width = view.shape[:2]
        accent = (0, 210, 255)
        cv2.rectangle(view, (0, 0), (width - 1, height - 1), accent, 3)
        x, y, box_width, box_height = acquisition_box(
            width, height, self.box_sizes[self.selected]
        )
        cv2.rectangle(view, (x, y), (x + box_width, y + box_height), accent, 2)
        cv2.drawMarker(view, (width // 2, height // 2), accent,
                       cv2.MARKER_CROSS, 20, 1)

        overlay = view.copy()
        cv2.rectangle(overlay, (0, 0), (width, 48), (12, 18, 24), -1)
        cv2.rectangle(overlay, (0, height - 42), (width, height), (12, 18, 24), -1)
        cv2.addWeighted(overlay, .72, view, .28, 0, view)
        cv2.putText(view, f"CAMERA {self.selected}", (16, 31),
                    cv2.FONT_HERSHEY_SIMPLEX, .72, (245, 245, 245), 2)
        cv2.putText(view, f"{self.algorithm}   ACQUIRE {self.box_sizes[self.selected]} px",
                    (178, 31), cv2.FONT_HERSHEY_SIMPLEX, .58, accent, 2)
        cv2.putText(view, self.status, (438, 31),
                    cv2.FONT_HERSHEY_SIMPLEX, .46, (245, 245, 245), 1)
        gyro_color = (70, 220, 100) if self.gyro_enabled else (120, 120, 120)
        cv2.rectangle(view, (526, 10), (629, 38), (35, 42, 48), -1)
        cv2.rectangle(view, (526, 10), (629, 38), gyro_color, 1)
        cv2.circle(view, (539, 24), 5, gyro_color, -1)
        cv2.putText(view, "GYRO ON" if self.gyro_enabled else "GYRO OFF",
                    (550, 29), cv2.FONT_HERSHEY_SIMPLEX, .40, gyro_color, 1)
        cv2.putText(view,
                    "1 2 3 camera   +/- box   SPACE acquire   G gyro   X stop   Q quit",
                    (14, height - 15), cv2.FONT_HERSHEY_SIMPLEX, .43,
                    (225, 225, 225), 1)

        if self.tracker_box is not None:
            box = self.tracker_box
            cv2.rectangle(
                view,
                (round(box.x), round(box.y)),
                (round(box.x + box.width), round(box.y + box.height)),
                (70, 255, 100), 2,
            )

        cv2.imshow(
            self.window,
            cv2.resize(view, None, fx=self.config.display_scale,
                       fy=self.config.display_scale),
        )
        self.needs_redraw = False

    def is_open(self) -> bool:
        try:
            return cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) >= 1.0
        except cv2.error:
            return False

    def close(self) -> None:
        cv2.destroyAllWindows()
