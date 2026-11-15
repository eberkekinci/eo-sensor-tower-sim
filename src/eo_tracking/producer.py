"""Bearing-only measurements using the unchanged appearance tracker's centre."""
import math
from .measurement import TrackingMeasurement
from .motion import ray_from_angles, angles_from_ray, camera_rotation

class MeasurementProducer:
    def __init__(self, config, width=640, height=512):
        self.config, self.width, self.height = config, width, height
        self.previous = None

    def reset(self):
        self.previous = None

    def measure(self, seq, meta, center, samples, gyro_enabled=True):
        focal = self.width / (2 * math.tan(meta.horizontal_fov_rad / 2))
        angles = tuple(math.atan((v-origin)/focal) for v, origin in
                       zip(center, (self.width/2, self.height/2)))
        ff, valid = (0., 0.), False
        old = self.previous
        if old and gyro_enabled and old.gyro_enabled and old.camera_id == meta.camera_id and old.horizontal_fov_rad == meta.horizontal_fov_rad:
            dt = (meta.sim_time_ns-old.sim_time_ns)/1e9
            if meta.sequence == old.frame_seq+1 and 0 < dt <= self.config.max_feedforward_interval_s:
                try:
                    predicted = angles_from_ray(camera_rotation(
                        ray_from_angles(math.radians(old.position_error_x), math.radians(old.position_error_y)),
                        samples, old.sim_time_ns, meta.sim_time_ns, self.config.gyro_max_gap_s))
                    ff = tuple(math.degrees(a-b)/dt for a,b in zip(angles,predicted))
                    valid = all(abs(v) <= self.config.max_feedforward_deg_s for v in ff)
                except ValueError:
                    pass
        if not valid:
            ff = (0., 0.)
        result = TrackingMeasurement(seq, meta.sequence, meta.sim_time_ns, meta.camera_id,
            meta.horizontal_fov_rad, True, valid, gyro_enabled,
            *map(math.degrees, angles), *ff)
        self.previous = result
        return result
