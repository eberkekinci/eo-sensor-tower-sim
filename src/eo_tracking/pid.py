"""Default track controller: simulation-clock visual PID, projected to motor velocity demands."""
import math
from dataclasses import dataclass
from .controller import TrackController, ControllerStatus, ResetEvent
from .motion import ray_from_angles, angles_from_ray, camera_rotation, apparent_rates, joint_jacobian, solve_rates

PAIRS = ('kp', 'ki', 'kd', 'max_rate_rad_s', 'max_acceleration_rad_s2')
MAY_BE_ZERO = ('ki', 'kd', 'deadband_px')

def clip(value, bound):
    return max(-bound, min(bound, value))

@dataclass(frozen=True)
class PidSettings:
    kp: tuple[float, float]
    ki: tuple[float, float]
    kd: tuple[float, float]
    integral_limit_rad_s: float
    derivative_filter_s: float
    feedforward_filter_s: float
    max_rate_rad_s: tuple[float, float]
    max_acceleration_rad_s2: tuple[float, float]
    deadband_px: float
    jacobian_min_determinant: float

def validate_pid_settings(settings, path, motor_max_rate_rad_s):
    """Exact keys, finite nonnegative numbers, positive except ki/kd/deadband, caps within motors."""
    data = dict(settings)
    if set(data) != set(PidSettings.__dataclass_fields__):
        raise ValueError(f'{path}: missing or unknown PID settings keys')
    for name, value in data.items():
        values = value if name in PAIRS else [value]
        if not isinstance(values, list) or (name in PAIRS and len(values) != 2):
            raise ValueError(f'{path}: {name} requires two numbers')
        for item in values:
            if type(item) not in (int, float) or not math.isfinite(item) or item < 0:
                raise ValueError(f'{path}: {name} must be finite and nonnegative')
            if name not in MAY_BE_ZERO and item == 0:
                raise ValueError(f'{path}: {name} must be positive')
    for name in PAIRS:
        data[name] = tuple(data[name])
    if any(a > b for a, b in zip(data['max_rate_rad_s'], motor_max_rate_rad_s)):
        raise ValueError("tracking rate caps exceed motor envelope")
    return PidSettings(**data)

class TrackingPid(TrackController):
    DIAGNOSTIC_FIELDS = tuple(f'{name}_{axis}' for name in (
        'p', 'i', 'd', 'ff', 'vehicle', 'error', 'raw', 'shaped', 'final', 'deadband')
        for axis in ('pan', 'tilt')) + ('saturated',)

    def __init__(self, setup):
        super().__init__(setup)
        self.config = validate_pid_settings(setup.settings, setup.tracking.controller.settings,
                                            setup.motor_max_rate_rad_s)
        self.gyro_max_gap_s = setup.tracking.gyro_max_gap_s
        self._clear()

    def _clear(self):
        self.integral = [0., 0.]
        self.derivative = [0., 0.]
        self.ff = [0., 0.]
        self.previous_error = None
        self.output = (0., 0.)
        self.error = (0., 0.)
        self.saturated = False
        # Diagnostics only: values the update below already computes.
        self.p_term = self.candidate = self.d_term = self.vehicle = (0., 0.)
        self.compensated_error = self.raw = self.shaped = (0., 0.)
        self.deadband_rad = 0.

    def reset(self, event):
        if event is ResetEvent.SETPOINT_CHANGED:
            output = self.output
            self._clear()
            self.output = output  # preserve M2 acceleration shaping
        else:
            self._clear()

    def update(self, inp):
        cfg = self.config
        measurement, now, dt = inp.measurement, inp.now_s, inp.dt_s
        tilt, joint_rates, samples = inp.joint_positions_rad[1], inp.joint_rates_rad_s, inp.gyro
        age = now - measurement.sim_time_ns/1e9
        ray = ray_from_angles(math.radians(measurement.position_error_x), math.radians(measurement.position_error_y))
        if measurement.gyro_enabled:
            ray = camera_rotation(ray, samples, measurement.sim_time_ns, round(now*1e9), self.gyro_max_gap_s)
        error = angles_from_ray(ray)
        ff = tuple(math.radians(v) if measurement.feedforward_valid else 0. for v in
                   (measurement.speed_feedforward_x, measurement.speed_feedforward_y))
        error = tuple(e+f*age for e,f in zip(error,ff))
        ray = ray_from_angles(*error)
        matrix = joint_jacobian(ray, tilt)
        vehicle = (0., 0.)
        if measurement.gyro_enabled and samples:
            pan, tilt_rate = joint_rates
            joint_omega = (-math.sin(tilt)*pan, tilt_rate, math.cos(tilt)*pan)
            vehicle = apparent_rates(ray, tuple(a-b for a,b in zip(samples[-1].angular_rate_rad_s, joint_omega)))
        # Geometry and compensation above must use the actual target bearing,
        # not the offset residual (especially away from boresight).
        error = tuple(e-d for e,d in zip(error, inp.desired_angles_rad))
        self.compensated_error = error
        deadband = math.atan(2*cfg.deadband_px*math.tan(measurement.horizontal_fov_rad/2)/inp.camera.width_px)
        self.deadband_rad = deadband
        error = tuple(0. if abs(e)<deadband else e for e in error)
        candidate = []
        for i in range(2):
            derivative = 0. if self.previous_error is None else (error[i]-self.previous_error[i])/dt
            self.derivative[i] += dt/(cfg.derivative_filter_s+dt)*(derivative-self.derivative[i])
            self.ff[i] += dt/(cfg.feedforward_filter_s+dt)*(ff[i]-self.ff[i])
            candidate.append(clip(self.integral[i]+cfg.ki[i]*error[i]*dt, cfg.integral_limit_rad_s))
        # Same operations, in the same order, as the single demand expression
        # -kp*e - candidate - kd*derivative - ff - vehicle.
        p_term = (-cfg.kp[0]*error[0], -cfg.kp[1]*error[1])
        d_term = (cfg.kd[0]*self.derivative[0], cfg.kd[1]*self.derivative[1])
        demand = tuple(p_term[i]-candidate[i]-d_term[i]-self.ff[i]-vehicle[i] for i in range(2))
        raw = solve_rates(matrix, demand, cfg.jacobian_min_determinant)
        shaped = tuple(self.output[i]+clip(clip(raw[i],cfg.max_rate_rad_s[i])-self.output[i], cfg.max_acceleration_rad_s2[i]*dt) for i in range(2))
        final = inp.limit_shape(shaped)
        self.saturated = any(abs(a-b)>1e-10 for a,b in zip(raw,final))
        # Coupled axes: freeze both integrators if any downstream constraint acts.
        if not self.saturated:
            self.integral = candidate
        self.p_term, self.candidate, self.d_term, self.vehicle = p_term, candidate, d_term, vehicle
        self.raw, self.shaped = raw, shaped
        self.previous_error, self.error, self.output = error, error, final
        return shaped

    def status(self):
        return ControllerStatus(self.error, self.saturated)

    def diagnostics(self):
        """Signed contributions to the image-angle demand (rad/s), the residual
        after compensation and offset (rad), joint rates (rad/s) and flags (1/0)."""
        p, c, d, f, v = self.p_term, self.candidate, self.d_term, self.ff, self.vehicle
        e, r, s, o, band = (self.compensated_error, self.raw, self.shaped, self.output,
                            self.deadband_rad)
        # One flat tuple, built directly: called every recorded step.
        return (float(p[0]), float(p[1]), -float(c[0]), -float(c[1]), -float(d[0]), -float(d[1]),
                -float(f[0]), -float(f[1]), -float(v[0]), -float(v[1]), float(e[0]), float(e[1]),
                float(r[0]), float(r[1]), float(s[0]), float(s[1]), float(o[0]), float(o[1]),
                float(abs(e[0]) < band), float(abs(e[1]) < band), float(self.saturated))

    def loop_model(self):
        cfg = self.config
        return {'type': 'pid', 'step_s': self.setup.step_s,
                'kp': list(cfg.kp), 'ki': list(cfg.ki), 'kd': list(cfg.kd),
                'integral_limit_rad_s': cfg.integral_limit_rad_s,
                'derivative_filter_s': cfg.derivative_filter_s,
                'feedforward_filter_s': cfg.feedforward_filter_s,
                'max_rate_rad_s': list(cfg.max_rate_rad_s),
                'max_acceleration_rad_s2': list(cfg.max_acceleration_rad_s2),
                'deadband_px': cfg.deadband_px}
