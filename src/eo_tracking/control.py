"""Measurement authority and freshness upstream of the unchanged safety layer."""
import math
from collections import deque
from eo_operator.control import OperatorControl
from eo_gimbal_control.commands import MovementCommand, FovCommand
from eo_gimbal_control.safety import limit_shaped_rate
from eo_acquisition.device_table import CAMERA_NAMES
from .measurement import TrackingMeasurement, encode
from .pid import TrackingPid

class TrackingOperatorControl(OperatorControl):
    def __init__(self, *args, tracking_config, **kwargs):
        super().__init__(*args, **kwargs)
        self.tracking_config = tracking_config
        self.pid = TrackingPid(tracking_config)
        self.measurement = None
        self.last_capture_ns = -1
        self.last_frame_seq = {}
        self.history = deque(maxlen=tracking_config.gyro_history_capacity)
        self.rows = deque(maxlen=tracking_config.diagnostic_capacity)
        self.previous_positions = None
        self.tick_dt = self.acquisition.basic_time_step_ms / 1000.
        self.offset_px = [0., 0.]
        self.camera_context = None
        self.automatic_authority = self.config.automatic_tracker_authority
        self.auto_tracker_armed = self.automatic_authority
        self.tracker_signal_valid = False
        self.last_tracker_packet_s = None
        self.authority_reason = ('waiting for target acquisition' if self.automatic_authority
                                 else 'explicit Manual/Tracker selection')

    def _camera(self, camera_id):
        return self.acquisition.cameras[CAMERA_NAMES[camera_id-1]]

    def _offset_request(self, args, reset=False):
        old = self.offset_px[:]
        if reset:
            self.offset_px = [0., 0.]
        else:
            axis, sign, tier = args
            index = 0 if axis == 'pan' else 1
            # OP1 pan sign is positive LEFT; image x is positive RIGHT.
            direction = int(sign) * (-1 if index == 0 else 1)
            cfg = self.tracking_config
            step = cfg.offset_fast_step_px if tier == 'fast' else cfg.offset_step_px
            camera = self._camera(1)  # all three frozen dimensions are identical
            bound = cfg.offset_bound_fraction * (camera.width_px, camera.height_px)[index]
            self.offset_px[index] = max(-bound, min(bound, old[index]+direction*step))
        if old != self.offset_px:
            output = self.pid.output
            self.pid.reset()
            self.pid.output = output  # preserve M2 acceleration shaping
            self.stats['offset_changes'] += 1
        self._set_message('offset centred' if reset else 'image offset adjusted')

    def _desired_angles(self, measurement):
        camera = self._camera(measurement.camera_id)
        focal = camera.width_px / (2*math.tan(measurement.horizontal_fov_rad/2))
        return tuple(math.atan(value/focal) for value in self.offset_px)

    def _stop_tower(self, now):
        self.measurement = None
        self.pid.reset()
        super()._stop_tower(now)

    def _manual(self, request, now, positions):
        """Preserve OP1 semantics and latch deliberate manual safety actions."""
        accepted = self.stats['manual_valid']
        mode_before = self.mode
        barrier = super()._manual(request, now, positions)
        if self.stats['manual_valid'] == accepted:
            return barrier
        if request.verb == 'MODE':
            self.auto_tracker_armed = False
            self.authority_reason = f'explicit {request.args[0].lower()} override'
        elif request.verb in ('STOP', 'FREEZE'):
            self.auto_tracker_armed = False
            self.authority_reason = 'operator safety stop; reacquire target to resume'
        elif mode_before == 'MANUAL' and request.verb in ('CENTER', 'NUDGE'):
            self.auto_tracker_armed = False
            self.authority_reason = 'manual tower command; reacquire target to resume'
        return barrier

    def _tracker(self, command, now, allow):
        if isinstance(command, FovCommand):
            return super()._tracker(command, now, allow)
        if not isinstance(command, TrackingMeasurement):
            self._refuse('measurement profile requires EOM2')
            return
        try:
            encode(command)
            age = now-command.sim_time_ns/1e9
            if (self.last_tracker_seq is not None and command.seq <= self.last_tracker_seq) or (command.sim_time_ns < self.last_capture_ns or (command.tracking_valid and command.sim_time_ns == self.last_capture_ns)):
                raise ValueError('replayed measurement')
            if command.tracking_valid and command.frame_seq <= self.last_frame_seq.get(command.camera_id, -1):
                raise ValueError('replayed camera frame')
            if not 0 <= age <= self.tracking_config.max_measurement_age_s or not 0 <= now-command.received_s <= self.control.safety.timeout_s:
                raise ValueError('stale/future measurement')
            if any(abs(v)>=89 for v in (command.position_error_x,command.position_error_y)):
                raise ValueError('bearing outside supported forward hemisphere')
            if any(abs(v)>self.tracking_config.max_feedforward_deg_s for v in (command.speed_feedforward_x,command.speed_feedforward_y)):
                raise ValueError('feedforward out of range')
        except ValueError as error:
            self._refuse(str(error))
            return
        self.last_tracker_seq, self.last_capture_ns = command.seq, command.sim_time_ns
        if command.tracking_valid:
            self.last_frame_seq[command.camera_id] = command.frame_seq
        self.stats['tracker_valid'] += 1
        self.camera_context = command
        self.last_tracker_packet_s = command.received_s
        self.tracker_signal_valid = command.tracking_valid
        if not command.tracking_valid:
            self.auto_tracker_armed = self.automatic_authority
            if allow and self.mode == 'TRACKER':
                self._stop_tower(now)
                self.mode = 'MANUAL'
                self.authority_reason = 'target cleared or lost'
                self._set_message('target unavailable — Manual authority automatic')
                self.stats['authority_auto_manual'] += 1
            elif self.automatic_authority and self.mode == 'MANUAL':
                self.authority_reason = 'waiting for target acquisition'
            self.stats['tracking_invalid'] += 1
            return
        if (self.automatic_authority and allow and self.mode != 'TRACKER'
                and self.auto_tracker_armed):
            self._stop_tower(now)
            self.mode = 'TRACKER'
            self.auto_tracker_armed = False
            self.authority_reason = 'valid target acquired'
            self._set_message('target acquired — Tracker authority automatic')
            self.stats['authority_auto_tracker'] += 1
        if not allow or self.mode != 'TRACKER':
            self.stats['tracker_ignored_manual'] += 1
            return
        self.tracker_received_s = command.received_s
        old = self.measurement
        if old is None or (old.camera_id,old.horizontal_fov_rad,old.gyro_enabled)!=(command.camera_id,command.horizontal_fov_rad,command.gyro_enabled):
            self.pid.reset()
        self.measurement = command
        self.stats['tracker_applied'] += 1

    def step(self, now, positions, manual, tracker):
        dt = self.tick_dt if self.last_step_s is None else now-self.last_step_s
        wheels = super().step(now, positions, manual, tracker)
        joint_rates = (0.,0.) if self.previous_positions is None else tuple((a-b)/dt for a,b in zip(positions,self.previous_positions))
        self.previous_positions = positions
        m = self.measurement
        if self.mode == 'TRACKER' and m is not None:
            if now-m.sim_time_ns/1e9 > self.tracking_config.max_measurement_age_s or now-m.received_s > self.control.safety.timeout_s:
                self.measurement = None
                self.pid.reset()
                self.stats['tracking_expired'] += 1
                if self.automatic_authority:
                    self.tracker_signal_valid = False
                    self.authority_reason = 'tracker data expired'
                    self._set_message('tracker data expired — motion stopped; clear target or use M',
                                      'warning')
            else:
                def shape(rates):
                    return tuple(limit_shaped_rate(rate,pos,self.control.limits_for(axis),self.control.limit_approach.approach_region_rad) for rate,pos,axis in zip(rates,positions,('pan','tilt')))
                try:
                    rates = self.pid.update(m,now,dt,positions[1],joint_rates,list(self.history),shape,
                        self._desired_angles(m), self._camera(m.camera_id).width_px)
                except ValueError as error:
                    self._stop_tower(now)
                    self.stats['projection_unavailable'] += 1
                    self._set_message(str(error), 'warning')
                else:
                    self._submit(MovementCommand(m.received_s,0,*rates),now)
                    self.rows.append(dict(sim_time_s=now,measurement_seq=m.seq,capture_ns=m.sim_time_ns,received_s=m.received_s,error_rad=self.pid.error,rates_rad_s=rates,saturated=self.pid.saturated,offset_px=self.offset_px[:],camera_id=m.camera_id,horizontal_fov_rad=m.horizontal_fov_rad))
        return wheels

    def status(self, now, positions):
        m = self.measurement
        context = self.camera_context
        valid = (self.mode == 'TRACKER' and m is not None
                 and 0 <= now-m.sim_time_ns/1e9 <= self.tracking_config.max_measurement_age_s
                 and 0 <= now-m.received_s <= self.control.safety.timeout_s)
        camera = self._camera(1)
        age = None if context is None else now-context.sim_time_ns/1e9
        return {**super().status(now,positions), 'tracking_valid':valid,
                'authority_policy':'AUTOMATIC' if self.automatic_authority else 'EXPLICIT',
                'authority_reason':self.authority_reason,
                'auto_tracker_armed':self.auto_tracker_armed,
                'tracker_signal_valid':self.tracker_signal_valid,
                'tracker_packet_age_s':None if self.last_tracker_packet_s is None else now-self.last_tracker_packet_s,
                'offset_px':self.offset_px[:],
                'offset_bounds_px':[self.tracking_config.offset_bound_fraction*v for v in (camera.width_px,camera.height_px)],
                'offset_deg':None if context is None else list(map(math.degrees,self._desired_angles(context))),
                'camera_id':None if context is None else context.camera_id,
                'horizontal_fov_rad':None if context is None else context.horizontal_fov_rad,
                'metadata_capture_ns':None if context is None else context.sim_time_ns,
                'metadata_age_s':age,
                'metadata_fresh':age is not None and 0 <= age <= self.tracking_config.max_measurement_age_s,
                'tracking_error_deg':[math.degrees(v) for v in self.pid.error],
                'pid_saturated':self.pid.saturated,
                'tracking_frame_seq':None if context is None else context.frame_seq,
                'gyro_enabled':None if context is None else context.gyro_enabled,
                'feedforward_valid':None if context is None else context.feedforward_valid}
