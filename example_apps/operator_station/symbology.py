"""The station's video window: the selected camera plus symbology, no command keys.

Drawn on the frame: the acquisition box, the boresight cross, the tracked box,
the aim point (boresight plus the simulator's image offset: where the tower
holds a tracked target) and the laser mark (where the rangefinder's beam lands,
computed from the published sensor geometry and the live range). A thin top strip names the camera, track state
and who has authority, since that is what an operator watching video needs.
"""
from __future__ import annotations

from typing import Any

import cv2
import numpy as np

WINDOW = "EO Operator Station"
FONT = cv2.FONT_HERSHEY_SIMPLEX
ACCENT = (0, 210, 255)          # BGR amber: acquisition box and boresight, as in the tracker
TRACK = (70, 255, 100)
AIM = (255, 190, 60)
TEXT = (240, 240, 240)
MUTED = (150, 150, 150)
ALERT = (60, 60, 240)
STRIP = (12, 18, 24)
LASER = (255, 80, 255)          # BGR magenta: distinct from every other mark


def to_bgr(frame: Any) -> np.ndarray:
    """A colour camera is YUYV colour; a monochrome camera carries luma only."""
    if not frame.monochrome:
        return cv2.cvtColor(frame.yuyv, cv2.COLOR_YUV2BGR_YUY2)
    return cv2.cvtColor(frame.yuyv[:, :, 0], cv2.COLOR_GRAY2BGR)


def _pair(value: Any) -> tuple[float, float] | None:
    if isinstance(value, (list, tuple)) and len(value) == 2:
        try:
            x, y = float(value[0]), float(value[1])
        except (TypeError, ValueError):
            return None
        if np.isfinite(x) and np.isfinite(y):
            return x, y
    return None


def authority_badge(status: dict[str, Any], connected: bool) -> tuple[str, tuple[int, int, int]]:
    if not connected:
        return "LINK LOST", ALERT
    mode = str(status.get("mode", "?")).upper()
    return mode, TRACK if mode == "TRACKER" else ACCENT


def render(image: np.ndarray | None, *, width: int, height: int, camera: int,
           algorithm: str, box_size: int, acquisition: tuple[int, int, int, int],
           track_box: tuple[float, float, float, float] | None, track_state: str,
           gyro_enabled: bool, status: dict[str, Any], connected: bool,
           laser: Any = None, laser_note: str = "", laser_warning: str | None = None) -> np.ndarray:
    if image is None:
        view = np.zeros((height, width, 3), np.uint8)
        cv2.putText(view, f"WAITING FOR CAMERA {camera}", (width // 2 - 170, height // 2),
                    FONT, .75, MUTED, 2)
    else:
        view = image.copy()
    height, width = view.shape[:2]
    centre = (width // 2, height // 2)

    x, y, w, h = acquisition
    cv2.rectangle(view, (x, y), (x + w, y + h), ACCENT, 1)
    cv2.drawMarker(view, centre, ACCENT, cv2.MARKER_CROSS, 20, 1)
    offset = _pair(status.get("offset_px"))
    if offset is not None and offset != (0.0, 0.0):
        aim = (round(centre[0] + offset[0]), round(centre[1] + offset[1]))
        cv2.line(view, centre, aim, AIM, 1, cv2.LINE_AA)
        cv2.drawMarker(view, aim, AIM, cv2.MARKER_DIAMOND, 14, 2)
    if track_box is not None:
        bx, by, bw, bh = track_box
        cv2.rectangle(view, (round(bx), round(by)), (round(bx + bw), round(by + bh)), TRACK, 2)
    if laser is not None:
        _draw_laser(view, laser)

    overlay = view.copy()
    cv2.rectangle(overlay, (0, 0), (width, 36), STRIP, -1)
    cv2.rectangle(overlay, (0, height - 26), (width, height), STRIP, -1)
    cv2.addWeighted(overlay, .72, view, .28, 0, view)
    cv2.putText(view, f"CAM {camera}  {algorithm.upper()}  BOX {box_size}", (10, 24), FONT, .55, TEXT, 1)
    state_colour = {"TRACKING": TRACK, "LOST": ALERT}.get(track_state, MUTED)
    cv2.putText(view, track_state, (236, 24), FONT, .55, state_colour, 2)
    cv2.putText(view, "GYRO ON" if gyro_enabled else "GYRO OFF", (370, 24), FONT, .45,
                TRACK if gyro_enabled else MUTED, 1)
    badge, badge_colour = authority_badge(status, connected)
    (text_width, _), _ = cv2.getTextSize(badge, FONT, .55, 2)
    cv2.rectangle(view, (width - text_width - 22, 6), (width - 6, 30), badge_colour, 1)
    cv2.putText(view, badge, (width - text_width - 14, 24), FONT, .55, badge_colour, 2)
    cv2.putText(view, "Commands: terminal   |   Window: Space/Esc STOP, Q quit",
                (10, height - 9), FONT, .42, TEXT, 1)
    if laser is None and laser_note:
        cv2.putText(view, laser_note, (10, height - 36), FONT, .42, MUTED, 1, cv2.LINE_AA)
    if laser_warning:
        text = f"LASER: {laser_warning}"
        (text_width, text_height), _ = cv2.getTextSize(text, FONT, .5, 1)
        cv2.rectangle(view, (8, 42), (16 + text_width, 50 + text_height), STRIP, -1)
        cv2.putText(view, text, (12, 46 + text_height), FONT, .5, ALERT, 1, cv2.LINE_AA)
    return view


def _draw_laser(view: np.ndarray, laser: Any) -> None:
    """A ringed cross at the beam's landing point, labelled with the range."""
    centre = (round(laser.u), round(laser.v))
    if laser.state == "hit":
        colour, label, thickness = LASER, f"{laser.range_m:.1f} m", 2
    elif laser.state == "no_return":
        colour, label, thickness = MUTED, "no return", 1
    else:
        colour, label, thickness = ALERT, "LRF stale", 2
    cv2.circle(view, centre, 7, colour, thickness, cv2.LINE_AA)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        cv2.line(view, (centre[0] + 9 * dx, centre[1] + 9 * dy),
                 (centre[0] + 14 * dx, centre[1] + 14 * dy), colour, thickness, cv2.LINE_AA)
    cv2.putText(view, label, (centre[0] + 16, centre[1] - 10), FONT, .45, colour, 1, cv2.LINE_AA)


class StationWindow:
    def __init__(self, scale: float) -> None:
        self.scale = scale
        cv2.namedWindow(WINDOW, cv2.WINDOW_GUI_NORMAL)

    def show(self, view: np.ndarray) -> None:
        if self.scale != 1.0:
            view = cv2.resize(view, None, fx=self.scale, fy=self.scale)
        cv2.imshow(WINDOW, view)

    def poll(self) -> int:
        """Pump window events; returns the key code (255 when none)."""
        return cv2.waitKey(1) & 0xFF

    def is_open(self) -> bool:
        try:
            return cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) >= 1.0
        except cv2.error:
            return False

    def close(self) -> None:
        cv2.destroyAllWindows()
