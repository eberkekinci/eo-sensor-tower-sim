'Source arbitration and measured-angle nudges, upstream of EO safety.'
from __future__ import annotations

import math
from collections import Counter
from dataclasses import replace

from eo_acquisition import device_table as dt
from eo_acquisition.config_loader import AcquisitionConfig
from eo_gimbal_control.commands import (
    CenterCommand, Command, CommandRejected, FovCommand, MovementCommand,
    StopCommand, resolve_fov, validate_envelope,
)
from eo_gimbal_control.safety import GimbalCommandController
from eo_gimbal_control.config import GimbalControlConfig, AxisLimits

from .config import OperatorConfig
from .protocol import OperatorRequest


def approach(value: float, target: float, delta: float) -> float:
    return value + max(-delta, min(delta, target - value))


class OperatorControl:
    def __init__(self, config: OperatorConfig, safety: GimbalCommandController,
                 acquisition: AcquisitionConfig, control: GimbalControlConfig) -> None:
        self.config, self.safety = config, safety
        if config.continuous_pan:
            control = replace(control, pan_limits=AxisLimits("pan", -math.inf, math.inf))
            safety.control = control
        self.acquisition, self.control = acquisition, control
        self.mode = "MANUAL"
        self.last_manual_seq: int | None = None
        self.last_tracker_seq: int | None = None
        self.manual_received_s: float | None = None
        self.tracker_received_s: float | None = None
        self.seq = 0
        self.target: list[float] | None = None
        self.rates = [0.0, 0.0]
        self.drive = {"throttle": (0.0, 0.0), "turn": (0.0, 0.0)}
        self.wheel_rates = [0.0, 0.0]
        #: None when this tower's operator drives the wheels; otherwise the refusal
        #: reason for DRIVE (only the first tower's operator drives them).
        self.drive_refusal: str | None = None
        self.last_step_s: float | None = None
        self.centering = False
        self.fov_targets_rad = {
            camera.camera_id: camera.initial_fov_rad
            for camera in acquisition.cameras.values() if camera.fov_commandable
        }
        self.stats: Counter = Counter()
        self.message = "ready"
        self.message_level = "info"
        self.message_seq = 0

    def _set_message(self, message: str, level: str = "info") -> None:
        """Publish one bounded status notice; this never writes to the terminal."""
        self.message = message
        self.message_level = level
        self.message_seq += 1

    def _submit(self, command: Command, now: float) -> None:
        self.seq += 1
        rejection = self.safety.submit(replace(command, seq=self.seq), now)
        if rejection is not None:
            raise RuntimeError(f"operator emitted an invalid safety command: {rejection}")

    def _stop_tower(self, now: float) -> None:
        self.target = None
        self.rates = [0.0, 0.0]
        self.centering = False
        self._submit(StopCommand(now, 0), now)

    def _halt_vehicle(self) -> None:
        self.drive = {"throttle": (0.0, 0.0), "turn": (0.0, 0.0)}
        self.wheel_rates = [0.0, 0.0]

    def _offset_request(self, args: tuple[str, ...], reset: bool = False) -> None:
        """Hook for image-offset requests; TrackingOperatorControl implements it."""
        self._refuse("image offsets require tracking control")

    def _refuse(self, message: str) -> None:
        self.stats["rejected"] += 1
        self._set_message(message, "warning")

    def _tracker(self, command: Command, now: float, allow: bool) -> None:
        """Apply a tracker FOV request. Trackers never command tower motion."""
        if not isinstance(command, FovCommand):
            self._refuse("tracker: motion commands are not accepted from trackers")
            return
        rejection = validate_envelope(command, now, self.last_tracker_seq)
        if rejection is None:
            resolved = resolve_fov(command, self.acquisition.cameras)
            if isinstance(resolved, CommandRejected):
                rejection = resolved
        if rejection:
            self._refuse(f"tracker: {rejection}")
            return
        self.last_tracker_seq = command.seq
        self.tracker_received_s = now
        self.stats["tracker_valid"] += 1
        if not allow or self.mode != "TRACKER":
            self.stats["tracker_ignored_manual"] += 1
            return
        self._submit(command, now)
        self.fov_targets_rad[command.camera_id] = command.fov_rad
        self.stats["tracker_applied"] += 1

    def _manual(self, request: OperatorRequest, now: float, positions: tuple[float, float]) -> bool:
        """True means an authority barrier: discard this step's tracker batch."""
        if self.last_manual_seq is not None and request.seq <= self.last_manual_seq:
            self._refuse("manual: stale sequence")
            return False
        self.last_manual_seq = request.seq
        self.manual_received_s = now
        self.stats["manual_valid"] += 1
        verb, args = request.verb, request.args
        if verb == "PING":
            return False
        if verb == "MODE":
            self._set_message(f"authority requested: {args[0].lower()}")
            if self.mode != args[0]:
                self._stop_tower(now)
                self.mode = args[0]
                return True
        elif verb == "STOP":
            self._set_message("all-stop requested")
            self._stop_tower(now)
            self._halt_vehicle()
            self.mode = "MANUAL"
            return True
        elif verb == "HALT":
            self._set_message("vehicle stop requested")
            self._halt_vehicle()
        elif verb == "OFFSET_RESET":
            self._offset_request((), reset=True)
        elif verb == "FREEZE":
            self._set_message("tower stop requested")
            self._stop_tower(now)
            self.mode = "MANUAL"
            return True
        elif verb == "CENTER":
            if self.mode != "MANUAL":
                self._refuse("centre requires Manual mode")
            else:
                self._set_message("centring requested")
                self._stop_tower(now)
                self._submit(CenterCommand(now, 0), now)
                self.centering = True
        elif verb == "NUDGE":
            if self.mode != "MANUAL":
                self._offset_request(args)
            else:
                self._set_message(f"{args[0]} nudge requested ({args[2]})")
                index = 0 if args[0] == "pan" else 1
                increment = math.radians(self.config.fast_nudge_deg if args[2] == "fast"
                                         else self.config.nudge_deg) * int(args[1])
                if self.target is None:
                    self.target = list(positions)
                    self.rates = list(self.safety.commanded_rates)
                self.centering = False
                limit = self.control.limits_for(args[0])
                ahead = math.radians(self.config.max_pending_deg)
                self.target[index] = max(limit.min_rad, positions[index] - ahead,
                                         min(limit.max_rad, positions[index] + ahead,
                                             self.target[index] + increment))
        elif verb == "DRIVE" and self.drive_refusal is not None:
            self._refuse(self.drive_refusal)
        elif verb == "DRIVE":
            self._set_message(f"vehicle {args[0]} pulse requested ({args[2]})")
            speed = (self.config.fast_wheel_speed_rad_s if args[2] == "fast"
                     else self.config.wheel_speed_rad_s)
            if args[0] == "turn":
                speed *= self.config.steer_fraction
            # Renew from NOW, never accumulate a queue of pulse durations.
            self.drive[args[0]] = (int(args[1]) * speed, now + self.config.wheel_pulse_s)
        elif verb == "ZOOM":
            self._set_message(f"camera {args[0]} zoom requested")
            camera_id, direction = map(int, args)
            if camera_id not in self.fov_targets_rad:
                carried = any(camera.camera_id == camera_id for camera in self.acquisition.cameras.values())
                self._refuse(f"camera {camera_id} has a fixed FOV" if carried
                             else f"camera {camera_id} is not on this tower")
                return False
            name = dt.CAMERA_NAMES[camera_id - 1]
            presets = sorted(self.acquisition.cameras[name].fov_presets_rad, reverse=True)
            target = self.fov_targets_rad[camera_id]
            index = min(range(len(presets)), key=lambda i: abs(presets[i] - target))
            fov = presets[max(0, min(len(presets) - 1, index + direction))]
            self._submit(FovCommand(now, 0, camera_id, fov), now)
            self.fov_targets_rad[camera_id] = fov
        return False

    def step(self, now: float, positions: tuple[float, float],
             manual: list[OperatorRequest], tracker: list[Command]) -> tuple[float, float]:
        if self.last_step_s is not None and now <= self.last_step_s:
            raise ValueError("operator simulation time must strictly increase")
        dt_s = 0.0 if self.last_step_s is None else now - self.last_step_s
        self.last_step_s = now
        barrier = False
        for request in manual:
            accepted_before = self.stats["manual_valid"]
            barrier = self._manual(request, now, positions) or barrier
            if request.verb == "STOP" and self.stats["manual_valid"] > accepted_before:
                # Consume sequence space too, so later packets in this batch
                # cannot be replayed after an explicit stop.
                self.last_manual_seq = max(r.seq for r in manual)
                break
        for command in tracker:
            self._tracker(command, now, allow=not barrier)

        connected = self.manual_received_s is not None and now - self.manual_received_s <= self.config.command_timeout_s
        if not connected:
            self.drive = {"throttle": (0.0, 0.0), "turn": (0.0, 0.0)}
            if self.mode == "MANUAL":
                self.target = None
                self.rates = [0.0, 0.0]
                # Ordinary nudges stop renewing MovementCommand and use its
                # timeout decay rather than hiding that safety path.
                if self.centering:
                    self._stop_tower(now)
        if self.mode == "MANUAL" and self.target is not None:
            tolerance = math.radians(self.config.nudge_tolerance_deg)
            accel = math.radians(self.config.nudge_acceleration_deg_s2)
            ceiling = math.radians(self.config.nudge_speed_deg_s)
            done = True
            for index, (position, target) in enumerate(zip(positions, self.target)):
                error = target - position
                desired = math.copysign(min(ceiling, abs(error) * self.config.nudge_gain_s_inv,
                                            math.sqrt(2 * accel * abs(error))), error)
                if abs(error) <= tolerance:
                    desired = 0.0
                self.rates[index] = approach(self.rates[index], desired, accel * dt_s)
                done = done and abs(error) <= tolerance and self.rates[index] == 0.0
            self._submit(MovementCommand(now, 0, *self.rates), now)
            if done:
                self.target = None  # nudge is a slew, not a perpetual position hold
                self._set_message("nudge complete")

        throttle, turn = (rate if now < deadline else 0.0 for rate, deadline in self.drive.values())
        desired_wheels = (throttle - turn, throttle + turn)
        scale = min(1.0, self.config.wheel_max_rad_s / max(1e-12, *(abs(x) for x in desired_wheels)))
        for index, demand in enumerate(desired_wheels):
            self.wheel_rates[index] = approach(self.wheel_rates[index], demand * scale,
                                               self.config.wheel_acceleration_rad_s2 * dt_s)
        return tuple(self.wheel_rates)

    def status(self, now: float, positions: tuple[float, float]) -> dict:
        return {
            "protocol": "OP1", "sim_time_s": now, "mode": self.mode,
            "manual_seq": self.last_manual_seq,
            "tracker_age_s": None if self.tracker_received_s is None else now - self.tracker_received_s,
            "pan_deg": math.degrees(positions[0]), "tilt_deg": math.degrees(positions[1]),
            "target_deg": None if self.target is None else [math.degrees(x) for x in self.target],
            "wheel_rates_rad_s": self.wheel_rates[:], "message": self.message,
            "notice": {"seq": self.message_seq, "level": self.message_level,
                       "text": self.message},
        }
