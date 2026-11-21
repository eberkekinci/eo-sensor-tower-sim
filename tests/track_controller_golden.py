"""Golden sequences for the tower's track controller.

Drives TrackingOperatorControl through deterministic scenarios and records,
per physics step, every command it submits, the safety layer's output, the
controller state, new diagnostic rows, and the changes in counters and OP1
status. tests/data/track_controller_golden.json was recorded from the PID
before it moved behind the TrackController base class; the comparison is exact.

Regenerate only on purpose:
    EO_REGENERATE_GOLDENS=1 .venv/bin/python tests/track_controller_golden.py
"""
from __future__ import annotations
import json
import math
import os
import sys
import time
from dataclasses import asdict, replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
from eo_tracking.config import load_tracking_config
from eo_tracking.control import TrackingOperatorControl
from eo_tracking.measurement import TrackingMeasurement
from eo_tracking.motion import GyroPoint
from test_manual_console import build, request

GOLDEN = ROOT / 'tests/data/track_controller_golden.json'
DT = .008
# Fields added after the goldens were recorded. They are checked separately
# and removed before the exact comparison.
NEW_STATUS_FIELDS = ('controller',)
NEW_COUNTERS = ('controller_errors', 'controller_output_refused')
# tracking_pid.json row fields, in order; rows are stored as value lists.
ROW_KEYS = ('sim_time_s', 'measurement_seq', 'capture_ns', 'received_s', 'error_rad',
            'rates_rad_s', 'saturated', 'offset_px', 'camera_id', 'horizontal_fov_rad')


def _plain(value):
    """JSON round trip: tuples become lists, floats stay bit-exact."""
    return json.loads(json.dumps(value, allow_nan=False))


class Rig:
    def __init__(self, *, automatic=True, pos=(0., 0.), step_timer=None):
        old = build()
        config = old.config if automatic else replace(old.config, automatic_tracker_authority=False)
        self.op = TrackingOperatorControl(config, old.safety, old.acquisition, old.control,
                                          tracking_config=load_tracking_config(ROOT))
        self.pos = list(pos)
        self.t = 1.  # so the first capture time (two steps earlier) is positive
        self.rates = (0., 0.)
        self.seq = 0
        self.frame_seq = {}
        self.manual_seq = 0
        self.gyro_seq = 0
        self.pos_log = {}
        self.submitted = []
        self.records = []
        self.rows_seen = 0
        self.prev_stats = {}
        self.prev_status = {}
        self.step_timer = step_timer
        submit = self.op._submit

        def recording_submit(command, now):
            self.submitted.append([type(command).__name__, asdict(command)])
            submit(command, now)
        self.op._submit = recording_submit

    @property
    def next_t(self):
        return round(self.t + DT, 9)

    def manual(self, verb, *args):
        self.manual_seq += 1
        return request(self.manual_seq, verb, *args)

    def measurement(self, capture_t, ex_deg, ey_deg, *, camera_id=1, fov_deg=70., valid=True,
                    gyro=False, ff_deg_s=None):
        self.seq += 1
        frame = self.frame_seq.get(camera_id, 0) + 1
        self.frame_seq[camera_id] = frame
        ff = (0., 0.) if ff_deg_s is None or not valid else ff_deg_s
        return TrackingMeasurement(
            seq=self.seq, frame_seq=frame, sim_time_ns=round(capture_t*1e9), camera_id=camera_id,
            horizontal_fov_rad=math.radians(fov_deg), tracking_valid=valid,
            feedforward_valid=ff_deg_s is not None and valid, gyro_enabled=gyro,
            position_error_x=ex_deg, position_error_y=ey_deg,
            speed_feedforward_x=ff[0], speed_feedforward_y=ff[1], received_s=self.next_t)

    def pos_at(self, t):
        return self.pos_log.get(round(t, 9), tuple(self.pos))

    def tick(self, packets=(), manual=(), gyro=None, integrate=True):
        self.t = self.next_t
        if gyro is not None:
            self.gyro_seq += 1
            self.op.history.append(GyroPoint(self.gyro_seq, round(self.t*1e9), tuple(gyro)))
        positions = tuple(self.pos)
        self.pos_log[self.t] = positions
        self.submitted = []
        if self.step_timer is None:
            self.op.step(self.t, positions, list(manual), list(packets))
        else:
            start = time.perf_counter_ns()
            self.op.step(self.t, positions, list(manual), list(packets))
            self.step_timer(time.perf_counter_ns() - start, self.submitted)
        out = self.op.safety.update(self.t, *positions)
        self.rates = (out.pan_rate_rad_s, out.tilt_rate_rad_s)
        if integrate:
            self.pos[0] += out.pan_rate_rad_s*DT
            self.pos[1] += out.tilt_rate_rad_s*DT
        self._record(positions, out)

    def _record(self, positions, out):
        op = self.op
        controller = op.controller
        stats = dict(op.stats)
        status = op.status(self.t, positions)
        for name in NEW_COUNTERS:
            if stats.pop(name, 0) != 0:
                raise AssertionError(f'{name} counted in a golden scenario')
        for name in NEW_STATUS_FIELDS:
            status.pop(name, None)
        rows = list(op.rows)[self.rows_seen:] if len(op.rows) < op.rows.maxlen else None
        if rows is None:
            raise AssertionError('golden scenario overflowed the diagnostic row buffer')
        self.rows_seen = len(op.rows)
        if any(tuple(row) != ROW_KEYS for row in rows):
            raise AssertionError('tracking_pid.json row fields changed')
        stats, status = _plain(stats), _plain(status)
        self.records.append(_plain({
            't': self.t,
            'commands': self.submitted,
            'output': [out.pan_rate_rad_s, out.tilt_rate_rad_s],
            'controller': [list(controller.error), controller.saturated, list(controller.output)],
            'rows': [list(row.values()) for row in rows],
            'stats': {k: v for k, v in stats.items() if self.prev_stats.get(k, ...) != v},
            'status': {k: v for k, v in status.items() if self.prev_status.get(k, ...) != v},
        }))
        self.prev_stats, self.prev_status = stats, status


def _target_errors(pos, target):
    """Image-angle errors (deg) for a target bearing in joint angles (rad)."""
    return math.degrees(pos[0]-target[0]), math.degrees(target[1]-pos[1])


def _payload_gyro(rig, yaw):
    """Payload gyro (camera frame) for vehicle yaw `yaw` plus the joint motion."""
    tilt = rig.pos[1]
    pan_total = yaw + rig.rates[0]
    return (-math.sin(tilt)*pan_total, rig.rates[1], math.cos(tilt)*pan_total)


def _track(rig, ticks, target, rate=(0., 0.), *, every=5, latency_ticks=2, ff=True, yaw=None,
           measure_gyro=False, camera_id=1, fov_deg=70., integrate=True, manual_at=None):
    """Measurements at 25 fps captured `latency_ticks` before reception.

    `rate` is the target's own angular motion (the feedforward a gyro-compensated
    tracker reports); vehicle `yaw` also drifts its bearing in joint angles and
    feeds the payload gyro history when given.
    """
    manual_at = manual_at or {}
    for i in range(ticks):
        packets = []
        if i % every == 0:
            capture = round(rig.next_t - latency_ticks*DT, 9)
            drift = (rate[0] - (yaw or 0.), rate[1])
            bearing = tuple(b + r*capture for b, r in zip(target, drift))
            ex, ey = _target_errors(rig.pos_at(capture), bearing)
            ff_deg = (math.degrees(-rate[0]), math.degrees(rate[1])) if ff else None
            packets = [rig.measurement(capture, ex, ey, camera_id=camera_id, fov_deg=fov_deg,
                                       gyro=measure_gyro, ff_deg_s=ff_deg)]
        manual = [rig.manual(*manual_at[i])] if i in manual_at else []
        gyro = None if yaw is None else _payload_gyro(rig, yaw)
        rig.tick(packets, manual, gyro=gyro, integrate=integrate)


def acquire_track(rig):
    _track(rig, 250, (-.08, .05), (.05, -.02))


def offset_change(rig):
    _track(rig, 200, (.04, -.03), (.02, .01), manual_at={
        60: ('NUDGE', 'pan', '1', 'fine'), 62: ('NUDGE', 'pan', '1', 'fine'),
        90: ('NUDGE', 'tilt', '-1', 'fast'), 120: ('NUDGE', 'pan', '1', 'fast'),
        121: ('NUDGE', 'pan', '1', 'fast'), 160: ('OFFSET_RESET',)})


def rate_cap_and_slew(rig):
    _track(rig, 150, (.6, -.45), ff=False)


def tilt_limit_shaping(rig):
    _track(rig, 150, (.05, 1.2), ff=False)


def deadband(rig):
    for i in range(90):
        packets = []
        if i % 5 == 0:
            small = i < 45
            packets = [rig.measurement(round(rig.next_t - 2*DT, 9), .05 if small else .3,
                                       -.08 if small else -.25)]
        rig.tick(packets, integrate=False)


def gyro_on(rig):
    _track(rig, 200, (.1, .04), (.02, .01), yaw=.15, measure_gyro=True)


def gyro_off(rig):
    _track(rig, 150, (.1, .04), (.02, .01), yaw=.15, measure_gyro=False)


def feedforward_valid_invalid(rig):
    _track(rig, 80, (.02, .01), (.08, -.03), ff=True)
    _track(rig, 80, (.02, .01), (.08, -.03), ff=False)


def source_changes(rig):
    _track(rig, 50, (.03, .02), (.01, 0.), yaw=.05)
    _track(rig, 50, (.03, .02), (.01, 0.), yaw=.05, camera_id=2, fov_deg=40.)
    _track(rig, 50, (.03, .02), (.01, 0.), yaw=.05, camera_id=2, fov_deg=30.)
    _track(rig, 50, (.03, .02), (.01, 0.), yaw=.05, camera_id=2, fov_deg=30., measure_gyro=True)
    _track(rig, 50, (.03, .02), (.01, 0.), yaw=.05, camera_id=1, fov_deg=70., measure_gyro=True)


def expiry_clear_stop_manual(rig):
    target = (.05, -.04)
    _track(rig, 40, target)
    for _ in range(40):  # tracker silent: measurement expires
        rig.tick()
    _track(rig, 20, target)  # expired measurement stays in TRACKER; tracking resumes
    rig.tick([rig.measurement(round(rig.next_t - 3*DT, 9), 0., 0., valid=False)])  # clear
    for _ in range(5):
        rig.tick()
    _track(rig, 40, target)  # automatic reacquire
    rig.tick(manual=[rig.manual('STOP')])
    _track(rig, 20, target)  # STOP latches Manual
    rig.tick([rig.measurement(round(rig.next_t - 3*DT, 9), 0., 0., valid=False)])
    _track(rig, 40, target)  # clear + reacquire resumes
    rig.tick(manual=[rig.manual('MODE', 'MANUAL')])
    _track(rig, 20, target)  # Manual override: measurements ignored
    rig.tick(manual=[rig.manual('MODE', 'TRACKER')])
    _track(rig, 40, target)


def projection_failure(rig):
    _track(rig, 40, (.05, .02), (.01, 0.), yaw=.08, measure_gyro=True)
    for i in range(10):  # payload gyro gap wider than gyro_max_gap_s
        packets = []
        if i % 5 == 4:
            capture = round(rig.next_t - 2*DT, 9)
            ex, ey = _target_errors(rig.pos_at(capture), (.05, .02))
            packets = [rig.measurement(capture, ex, ey, gyro=True)]
        rig.tick(packets)
    _track(rig, 40, (.05, .02), (.01, 0.), yaw=.08, measure_gyro=True)


SCENARIOS = {
    'acquire_track': (acquire_track, {}),
    'offset_change': (offset_change, {}),
    'rate_cap_and_slew': (rate_cap_and_slew, {}),
    'tilt_limit_shaping': (tilt_limit_shaping, {'pos': (0., 1.03)}),
    'deadband': (deadband, {}),
    'gyro_on': (gyro_on, {}),
    'gyro_off': (gyro_off, {}),
    'feedforward_valid_invalid': (feedforward_valid_invalid, {}),
    'source_changes': (source_changes, {}),
    'expiry_clear_stop_manual': (expiry_clear_stop_manual, {}),
    'projection_failure': (projection_failure, {}),
}


def run_scenario(name, step_timer=None):
    scenario, options = SCENARIOS[name]
    rig = Rig(step_timer=step_timer, **options)
    scenario(rig)
    return rig.records


def run_all():
    return {name: run_scenario(name) for name in SCENARIOS}


def main():
    if os.environ.get('EO_REGENERATE_GOLDENS') != '1':
        print('Refusing to overwrite the goldens; set EO_REGENERATE_GOLDENS=1 to regenerate.')
        return 2
    GOLDEN.parent.mkdir(parents=True, exist_ok=True)
    GOLDEN.write_text(json.dumps(run_all(), allow_nan=False, separators=(',', ':')) + '\n',
                      encoding='utf-8')
    print(f'wrote {GOLDEN}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
