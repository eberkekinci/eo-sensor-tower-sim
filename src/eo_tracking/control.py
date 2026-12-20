"""Measurement authority and freshness upstream of the unchanged safety layer."""
import math
import time
from collections import deque
from eo_operator.control import OperatorControl
from eo_gimbal_control.commands import MovementCommand, FovCommand
from eo_gimbal_control.safety import limit_shaped_rate
from eo_acquisition.device_table import CAMERA_NAMES
from .measurement import TrackingMeasurement, encode
from .controller import (ControlInput, ControllerStatus, ResetEvent, camera_models,
                         controller_name, load_track_controller)

_INF = math.inf

class TrackingOperatorControl(OperatorControl):
    def __init__(self, *args, tracking_config, controller=None, **kwargs):
        super().__init__(*args, **kwargs)
        #: eo_debug.tower.ControlTrace while --debug-tracking records; None otherwise.
        self.debug = None
        self.tracking_config = tracking_config
        self.tick_dt = self.acquisition.basic_time_step_ms / 1000.
        self.camera_models = camera_models(self.acquisition)
        #: Image dimensions for offsets: the lowest-id carried camera (all are 640x512).
        self.reference_camera = next(iter(self.acquisition.cameras.values()))
        # The safety layer validates movement against these motors; the
        # controller's output is checked against the same envelope first.
        self.motors = (self.safety.pan_motor, self.safety.tilt_motor)
        self._rate_bounds = tuple(v for m in self.motors for v in (m.min_rate_rad_s, m.max_rate_rad_s))
        if controller is None:
            from eo_runtime.paths import project_root
            controller = load_track_controller(
                project_root(), tracking_config, step_s=self.tick_dt, cameras=self.camera_models,
                motor_max_rate_rad_s=tuple(m.max_rate_rad_s for m in self.motors))
        self.controller = controller
        self.controller_name = controller_name(controller)
        self.controller_status = None
        self._controller_status_ok = True
        self.stats['controller_errors'] = 0
        self.stats['controller_output_refused'] = 0
        self._refresh_controller_status()
        self.measurement = None
        self.last_capture_ns = -1
        self.last_frame_seq = {}
        self.history = deque(maxlen=tracking_config.gyro_history_capacity)
        self.rows = deque(maxlen=tracking_config.diagnostic_capacity)
        self.previous_positions = None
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
            camera = self.reference_camera  # every frozen camera has the same dimensions
            bound = cfg.offset_bound_fraction * (camera.width_px, camera.height_px)[index]
            self.offset_px[index] = max(-bound, min(bound, old[index]+direction*step))
        if old != self.offset_px:
            self._reset_controller(ResetEvent.SETPOINT_CHANGED, self.last_step_s)
            self.stats['offset_changes'] += 1
        self._set_message('offset centred' if reset else 'image offset adjusted')

    def _desired_angles(self, measurement):
        camera = self._camera(measurement.camera_id)
        focal = camera.width_px / (2*math.tan(measurement.horizontal_fov_rad/2))
        return tuple(math.atan(value/focal) for value in self.offset_px)

    def _stop_tower(self, now):
        self.measurement = None
        self._reset_controller(ResetEvent.STOPPED, now)
        super()._stop_tower(now)

    def _controller_failed(self, what, error):
        self.stats['controller_errors'] += 1
        self._set_message(f'track controller {what} failed: {type(error).__name__}: {error}',
                          'warning')

    def _reset_controller(self, event, now):
        """A failing reset is counted; the tower still stops when tracking."""
        if self.debug is not None:
            self.debug.reset(event)
        try:
            self.controller.reset(event)
        except Exception as error:
            self._controller_failed('reset', error)
            self._refresh_controller_status()
            if event is not ResetEvent.STOPPED and self.mode == 'TRACKER' and now is not None:
                self.measurement = None
                super()._stop_tower(now)
            return False
        self._refresh_controller_status()
        return True

    def _refresh_controller_status(self):
        """Cache status() once per update or reset; status and rows read the cache."""
        try:
            status = self.controller.status()
            if status is not None and not _valid_status(status):
                raise ValueError(f'status() returned {status!r}; expected ControllerStatus '
                                 'with two finite error_rad values and a bool saturated, or None')
        except Exception as error:
            if self._controller_status_ok:
                self._controller_failed('status', error)
            else:
                self.stats['controller_errors'] += 1
            self._controller_status_ok = False
            status = None
        else:
            self._controller_status_ok = True
        self.controller_status = status

    def _output_refusal(self, rates):
        # Fast path, every step: two floats inside the envelope (NaN fails the comparisons).
        if type(rates) is tuple and len(rates) == 2:
            pan, tilt = rates
            pan_min, pan_max, tilt_min, tilt_max = self._rate_bounds
            if (type(pan) is float and type(tilt) is float
                    and pan_min <= pan <= pan_max and tilt_min <= tilt <= tilt_max):
                return None
        if not isinstance(rates, (tuple, list)) or len(rates) != 2:
            return f'returned {type(rates).__name__}, not a (pan, tilt) pair'
        for axis, rate, motor in zip(('pan', 'tilt'), rates, self.motors):
            if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate):
                return f'{axis} rate {rate!r} is not a finite number'
            if not motor.min_rate_rad_s <= rate <= motor.max_rate_rad_s:
                return (f'{axis} rate {float(rate):.6f} rad/s is outside '
                        f'[{motor.min_rate_rad_s:.6f}, {motor.max_rate_rad_s:.6f}]')
        return None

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
            if self.debug is None:
                return super()._tracker(command, now, allow)
            return self._debug_fov(command, now, allow)
        if not isinstance(command, TrackingMeasurement):
            self._refuse('measurement profile requires EOM2')
            if self.debug is not None:
                self.debug.packet(now, command, 'refused', self.message)
            return
        try:
            encode(command)
            age = now-command.sim_time_ns/1e9
            if (self.last_tracker_seq is not None and command.seq <= self.last_tracker_seq) or (command.sim_time_ns < self.last_capture_ns or (command.tracking_valid and command.sim_time_ns == self.last_capture_ns)):
                raise ValueError('replayed measurement')
            if command.camera_id not in self.camera_models:
                raise ValueError(f'EOM2 camera_id {command.camera_id} is not on this tower')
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
            if self.debug is not None:
                self.debug.packet(now, command, 'refused', self.message)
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
            if self.debug is not None:
                self.debug.packet(now, command, 'cleared', self.authority_reason)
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
            if self.debug is not None:
                self.debug.packet(now, command, 'ignored_manual', self.authority_reason)
            return
        self.tracker_received_s = command.received_s
        old = self.measurement
        if old is None or (old.camera_id,old.horizontal_fov_rad,old.gyro_enabled)!=(command.camera_id,command.horizontal_fov_rad,command.gyro_enabled):
            if not self._reset_controller(ResetEvent.NEW_SOURCE, now):
                if self.debug is not None:
                    self.debug.packet(now, command, 'controller_fault', self.message)
                return
        self.measurement = command
        self.stats['tracker_applied'] += 1
        if self.debug is not None:
            self.debug.packet(now, command, 'applied', None)

    def _debug_fov(self, command, now, allow):
        """Tracker FOV request while recording: the base handling plus its outcome."""
        applied, ignored = self.stats['tracker_applied'], self.stats['tracker_ignored_manual']
        super()._tracker(command, now, allow)
        if self.stats['tracker_applied'] != applied:
            self.debug.packet(now, command, 'applied', None)
        elif self.stats['tracker_ignored_manual'] != ignored:
            self.debug.packet(now, command, 'ignored_manual', self.authority_reason)
        else:
            self.debug.packet(now, command, 'refused', self.message)

    def step(self, now, positions, manual, tracker):
        dt = self.tick_dt if self.last_step_s is None else now-self.last_step_s
        wheels = super().step(now, positions, manual, tracker)
        joint_rates = (0.,0.) if self.previous_positions is None else tuple((a-b)/dt for a,b in zip(positions,self.previous_positions))
        self.previous_positions = positions
        debug = self.debug
        if debug is not None:
            debug.joint_rates = joint_rates
        m = self.measurement
        if self.mode == 'TRACKER' and m is not None:
            if now-m.sim_time_ns/1e9 > self.tracking_config.max_measurement_age_s or now-m.received_s > self.control.safety.timeout_s:
                self.measurement = None
                self._reset_controller(ResetEvent.EXPIRED, now)
                self.stats['tracking_expired'] += 1
                if self.automatic_authority:
                    self.tracker_signal_valid = False
                    self.authority_reason = 'tracker data expired'
                    self._set_message('tracker data expired — motion stopped; clear target or use M',
                                      'warning')
            else:
                def shape(rates):
                    return tuple(limit_shaped_rate(rate,pos,self.control.limits_for(axis),self.control.limit_approach.approach_region_rad) for rate,pos,axis in zip(rates,positions,('pan','tilt')))
                inp = ControlInput(now, dt, m, positions, joint_rates, list(self.history),
                                   self._desired_angles(m), self.camera_models[m.camera_id], shape)
                try:
                    if debug is None:
                        rates = self.controller.update(inp)
                    else:
                        start = time.perf_counter_ns()
                        try:
                            rates = self.controller.update(inp)
                        finally:
                            debug.call_ns = time.perf_counter_ns() - start
                except ValueError as error:
                    self._stop_tower(now)
                    self.stats['projection_unavailable'] += 1
                    self._set_message(str(error), 'warning')
                except Exception as error:
                    self._stop_tower(now)
                    self._controller_failed('update', error)
                else:
                    refusal = self._output_refusal(rates)
                    if refusal is not None:
                        # Never submitted: the safety layer would reject it.
                        self._stop_tower(now)
                        self.stats['controller_output_refused'] += 1
                        self._set_message(f'track controller output refused: {refusal}', 'warning')
                    else:
                        self._refresh_controller_status()
                        status = self.controller_status
                        self._submit(MovementCommand(m.received_s,0,*rates),now)
                        if debug is not None:
                            self._debug_output(debug, rates)
                        self.rows.append(dict(sim_time_s=now,measurement_seq=m.seq,capture_ns=m.sim_time_ns,received_s=m.received_s,error_rad=None if status is None else status.error_rad,rates_rad_s=rates,saturated=None if status is None else status.saturated,offset_px=self.offset_px[:],camera_id=m.camera_id,horizontal_fov_rad=m.horizontal_fov_rad))
        return wheels

    def _debug_output(self, debug, rates):
        """Recording only: the submitted output and the controller's diagnostics."""
        debug.output = tuple(rates)
        try:
            debug.diagnostics = tuple(self.controller.diagnostics())
        except Exception:
            debug.recorder.diagnostic_errors += 1

    def status(self, now, positions):
        m = self.measurement
        context = self.camera_context
        valid = (self.mode == 'TRACKER' and m is not None
                 and 0 <= now-m.sim_time_ns/1e9 <= self.tracking_config.max_measurement_age_s
                 and 0 <= now-m.received_s <= self.control.safety.timeout_s)
        camera = self.reference_camera
        status = self.controller_status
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
                'tracking_error_deg':None if status is None else [math.degrees(v) for v in status.error_rad],
                'pid_saturated':None if status is None else status.saturated,
                'controller':self.controller_name,
                'tracking_frame_seq':None if context is None else context.frame_seq,
                'gyro_enabled':None if context is None else context.gyro_enabled,
                'feedforward_valid':None if context is None else context.feedforward_valid}


def _valid_status(status):
    # Fast path, every step: exact types with finite floats (NaN fails the comparisons).
    if type(status) is ControllerStatus and type(status.saturated) is bool:
        error = status.error_rad
        if type(error) is tuple and len(error) == 2:
            x, y = error
            if type(x) is float and type(y) is float and -_INF < x < _INF and -_INF < y < _INF:
                return True
    if not isinstance(status, ControllerStatus) or type(status.saturated) is not bool:
        return False
    error = status.error_rad
    return (isinstance(error, (tuple, list)) and len(error) == 2
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                    for v in error))
