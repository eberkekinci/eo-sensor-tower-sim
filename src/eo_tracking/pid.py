"""Simulation-clock visual PID, projected to physical motor velocity demands."""
import math
from .motion import ray_from_angles, angles_from_ray, camera_rotation, apparent_rates, joint_jacobian, solve_rates

def clip(value, bound):
    return max(-bound, min(bound, value))

class TrackingPid:
    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self):
        self.integral = [0., 0.]
        self.derivative = [0., 0.]
        self.ff = [0., 0.]
        self.previous_error = None
        self.output = (0., 0.)
        self.error = (0., 0.)
        self.saturated = False

    def update(self, measurement, now, dt, tilt, joint_rates, samples, limit_shape,
               desired_angles=(0., 0.), width_px=640):
        cfg = self.config
        age = now - measurement.sim_time_ns/1e9
        ray = ray_from_angles(math.radians(measurement.position_error_x), math.radians(measurement.position_error_y))
        if measurement.gyro_enabled:
            ray = camera_rotation(ray, samples, measurement.sim_time_ns, round(now*1e9), cfg.gyro_max_gap_s)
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
        error = tuple(e-d for e,d in zip(error, desired_angles))
        deadband = math.atan(2*cfg.deadband_px*math.tan(measurement.horizontal_fov_rad/2)/width_px)
        error = tuple(0. if abs(e)<deadband else e for e in error)
        candidate = []
        for i in range(2):
            derivative = 0. if self.previous_error is None else (error[i]-self.previous_error[i])/dt
            self.derivative[i] += dt/(cfg.derivative_filter_s+dt)*(derivative-self.derivative[i])
            self.ff[i] += dt/(cfg.feedforward_filter_s+dt)*(ff[i]-self.ff[i])
            candidate.append(clip(self.integral[i]+cfg.ki[i]*error[i]*dt, cfg.integral_limit_rad_s))
        demand = tuple(-cfg.kp[i]*error[i]-candidate[i]-cfg.kd[i]*self.derivative[i]-self.ff[i]-vehicle[i] for i in range(2))
        raw = solve_rates(matrix, demand, cfg.jacobian_min_determinant)
        shaped = tuple(self.output[i]+clip(clip(raw[i],cfg.max_rate_rad_s[i])-self.output[i], cfg.max_acceleration_rad_s2[i]*dt) for i in range(2))
        final = limit_shape(shaped)
        self.saturated = any(abs(a-b)>1e-10 for a,b in zip(raw,final))
        # Coupled axes: freeze both integrators if any downstream constraint acts.
        if not self.saturated:
            self.integral = candidate
        self.previous_error, self.error, self.output = error, error, final
        return shaped
