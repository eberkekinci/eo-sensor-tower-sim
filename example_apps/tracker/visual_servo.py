"""Small visual-only P controller; no target state estimation or prediction."""
from __future__ import annotations
import math
from dataclasses import dataclass

@dataclass(frozen=True)
class VisualCommand:
    error_x_px: float; error_y_px: float; pan_error_rad: float; tilt_error_rad: float
    pan_rate_rad_s: float; tilt_rate_rad_s: float

def visual_command(u: float, v: float, width: int, height: int, horizontal_fov_rad: float,
                   kp_pan: float, kp_tilt: float, deadband_px: float,
                   max_pan_rate: float, max_tilt_rate: float) -> VisualCommand:
    """Map image displacement to bounded rate signs fixed by docs/frames.md."""
    fx=width/2/math.tan(horizontal_fov_rad/2); fy=fx
    dx,dy=u-width/2,v-height/2
    if abs(dx)<=deadband_px: dx=0.0
    if abs(dy)<=deadband_px: dy=0.0
    pan_error=math.atan(dx/fx); tilt_error=math.atan(dy/fy)
    pan,tilt=rate_command_from_errors(
        pan_error,tilt_error,kp_pan,kp_tilt,max_pan_rate,max_tilt_rate)
    return VisualCommand(dx,dy,pan_error,tilt_error,pan,tilt)


def rate_command_from_errors(pan_error_rad: float, tilt_error_rad: float,
                             kp_pan: float, kp_tilt: float,
                             max_pan_rate: float, max_tilt_rate: float) -> tuple[float,float]:
    """Apply the frozen visual-servo signs and configured rate saturation."""
    pan=max(-max_pan_rate,min(max_pan_rate,-kp_pan*pan_error_rad))
    tilt=max(-max_tilt_rate,min(max_tilt_rate,+kp_tilt*tilt_error_rad))
    return pan,tilt
