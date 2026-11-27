"""Teaching example of a custom track controller (not tuned for production).

Proportional on the bearing error plus the tracker's feedforward, projected to
joint rates and clamped to its own caps. Select it in config/tracking_control.json:
    "controller": {"class": "eo_tracking.example_controller:ProportionalController",
                   "settings": "config/controllers/example_proportional.json"}
See docs/how-to/custom-controller.md.
"""
import math
from eo_tracking.controller import ControllerStatus, TrackController
from eo_tracking.motion import angles_from_ray, camera_rotation, joint_jacobian, ray_from_angles, solve_rates


class ProportionalController(TrackController):
    def __init__(self, setup):
        super().__init__(setup)
        s = setup.settings
        if set(s) != {'gain_per_s', 'max_rate_rad_s', 'use_gyro'} or type(s['use_gyro']) is not bool:
            raise ValueError('example_proportional settings need gain_per_s, max_rate_rad_s, use_gyro')
        self.gain = tuple(float(v) for v in s['gain_per_s'])
        self.caps = tuple(float(v) for v in s['max_rate_rad_s'])
        if len(self.gain) != 2 or len(self.caps) != 2 or not all(0 < v < math.inf for v in self.gain + self.caps):
            raise ValueError('gain_per_s and max_rate_rad_s need two positive finite numbers')
        if any(cap > motor for cap, motor in zip(self.caps, setup.motor_max_rate_rad_s)):
            raise ValueError('example rate caps exceed the motor envelope')
        self.use_gyro = s['use_gyro']
        self.reset(None)

    def reset(self, event):
        self.error, self.saturated = (0., 0.), False

    def update(self, inp):
        m = inp.measurement
        ray = ray_from_angles(math.radians(m.position_error_x), math.radians(m.position_error_y))
        if self.use_gyro and m.gyro_enabled:  # undo camera rotation since capture
            ray = camera_rotation(ray, inp.gyro, m.sim_time_ns, round(inp.now_s*1e9),
                                  self.setup.tracking.gyro_max_gap_s)
        ff = (math.radians(m.speed_feedforward_x), math.radians(m.speed_feedforward_y)) \
            if m.feedforward_valid else (0., 0.)
        age = inp.now_s - m.sim_time_ns/1e9
        bearing = tuple(b + f*age for b, f in zip(angles_from_ray(ray), ff))  # predicted to now
        self.error = tuple(b - d for b, d in zip(bearing, inp.desired_angles_rad))
        # Desired image-angle rate: shrink the error, cancel the target's own motion.
        demand = tuple(-k*e - f for k, e, f in zip(self.gain, self.error, ff))
        jacobian = joint_jacobian(ray_from_angles(*bearing), inp.joint_positions_rad[1])
        rates = solve_rates(jacobian, demand, 0.1)
        self.saturated = any(abs(r) > c for r, c in zip(rates, self.caps))
        return tuple(max(-c, min(c, r)) for r, c in zip(rates, self.caps))

    def status(self):
        return ControllerStatus(self.error, self.saturated)
