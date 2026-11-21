# Tracking debug recording

`--debug-tracking` records what an offline analysis needs to check a tracking run
link by link against simulator truth: the target and tower truth, every tracker
packet the tower handled, every camera frame's FOV, and the track controller's
inputs, outputs and diagnostics on every physics step. It tells tracker faults
(wrong FOV or camera model, timestamps, feedforward, noise, wrong target) apart
from tower faults (controller tuning, saturation, motor lag).

Truth never reaches the control path. It is written to files and read only after
the run. This page covers the recording; ground-truth tracking-error reporting
(the analyser) is not part of the project yet.

## Enabling

```shell
python scripts/run_example.py single_drone --debug-tracking --headless --quit --duration 60 --output outputs/debug_run_1
```

The flag turns on `--truth` (the scene writes `ground_truth.csv`) and the tower
recorder (environment `EO_TRACKING_DEBUG=1`, set by the launcher). The run's
`run.json` records `"debug_tracking": true` and `"truth": true`. The tower
prints `[operator] tracking debug recording: <dir>` at startup.

Off is the default. Then the tower, its track-controller wrapper and the camera
senders hold `None` instead of a recorder, each hook is one `None` check, no
recorder module is imported and no file is created.

## Files

| File | Written by | Rows |
|---|---|---|
| `<run>/ground_truth.csv` | scene Supervisor | t=0, then every step ([truth fields](../tutorials/create-a-world.md#truth-fields)) |
| `<run>/operator/tracking_debug/steps.csv` | tower, simulation thread | every physics step, after the safety layer's update |
| `<run>/operator/tracking_debug/packets.csv` | tower, simulation thread | every tracker packet the tower control handled |
| `<run>/operator/tracking_debug/frames.csv` | tower, simulation thread | every camera frame sample |
| `<run>/operator/tracking_debug/frame_metadata.csv` | camera sender workers | every camera metadata record sent |
| `<run>/operator/tracking_debug/run.json` | tower | identity at start, recorder statistics at shutdown |

Empty CSV fields mean "none" (no measurement held, controller not called this
step). Simulation times are seconds; `*_ns` columns are integer nanoseconds of
simulation time, the same values as the wire's `sim_time_ns`.

### steps.csv

| Column | Meaning |
|---|---|
| `step_index`, `sim_time_s` | Tower step (0-based) and its simulation time |
| `mode`, `authority_reason` | `MANUAL` or `TRACKER` and the tower's reason text, after this step |
| `measurement_seq`, `measurement_capture_ns`, `measurement_age_s`, `measurement_camera_id`, `measurement_fov_rad` | The measurement the tower holds after this step; age is `sim_time_s` minus capture |
| `pan_rad`, `tilt_rad` | Joint encoder angles this step |
| `joint_pan_rate_rad_s`, `joint_tilt_rate_rad_s` | Joint rates the controller saw (differenced encoders) |
| `controller_pan_rate_rad_s`, `controller_tilt_rate_rad_s` | The controller's submitted output; empty when it was not called or its output was refused |
| `commanded_pan_rate_rad_s`, `commanded_tilt_rate_rad_s` | The safety layer's rate setpoint after shaping, timeout decay and STOP |
| `measured_pan_rate_rad_s`, `measured_tilt_rate_rad_s` | Measured joint rates from the gimbal report |
| `gyro_x_rad_s`, `gyro_y_rad_s`, `gyro_z_rad_s` | Latest payload gyro sample (camera frame) |
| `offset_x_px`, `offset_y_px` | The operator's image offset |
| `controller_call_ns` | Wall time of the controller's `update` call |
| `reset_events` | `ResetEvent` names issued this step, `|`-separated |
| `ctl_<name>` | One column per name in the controller's `DIAGNOSTIC_FIELDS`, from `diagnostics()` after a submitted update |

`diagnostics()` is called only while recording. A controller that returns the
wrong number of values gets empty `ctl_` columns, counted in `run.json`.

### packets.csv

`received_s`, `kind` (`measurement`, `fov` or `other`), `seq`, `frame_seq`,
`capture_ns`, `camera_id`, `fov_rad`, `tracking_valid`, `feedforward_valid`,
`gyro_enabled`, `error_x_deg`, `error_y_deg`, `feedforward_x_deg_s`,
`feedforward_y_deg_s`, `outcome`, `reason`.

| `outcome` | Meaning (`reason`) |
|---|---|
| `applied` | Became the held measurement, or an FOV request the tower applied |
| `cleared` | A valid "target cleared or lost" packet (the authority reason) |
| `ignored_manual` | Valid, but the tower was in Manual (the authority reason) |
| `refused` | Failed validation (the refusal text: replay, stale, out of range, …) |
| `controller_fault` | Valid, but the controller's `reset(NEW_SOURCE)` raised |

Datagrams the receiver could not decode never reach the tower control; they are
in `operator/diagnostics.csv` as `network_command_rejected` with their reason.

### frames.csv and frame_metadata.csv

`frames.csv`: `camera_id`, `frame_seq`, `capture_ns`, `actual_fov_rad`. Frames are
captured before the tower applies this step's FOV change, so `actual_fov_rad` is
the FOV applied before the capturing step: the one the frame was rendered with.

`frame_metadata.csv`: `camera_id`, `frame_seq`, `capture_ns`, `metadata_fov_rad`.
The metadata sender reads the FOV when it sends, which can be newer than capture
during a zoom ([camera metadata](protocols.md#video-and-matched-frame-metadata)).
Join the two files on `camera_id` and `frame_seq`. A frame missing from
`frame_metadata.csv` was dropped from the bounded send queue. Compare a tracker's
`fov_rad` with `metadata_fov_rad` (what it was told) before blaming it for a
mismatch with `actual_fov_rad`.

### run.json

Controller class and settings, the shared tracking configuration, camera models,
motor rate envelope and joint limits, timing profile, step, the published sensor
geometry (version and frames), the truth timing rule id, the controller's
diagnostic field names, each file's columns and, at shutdown, `recording`: per
file the rows appended and written, drops, writer errors and the append cost
(mean and maximum ns), plus `complete`. A recording with drops, a writer error or
a diagnostics length mismatch has `"complete": false`; an analysis must refuse
it. While the run is still going, `recording.state` is `recording`.

## How recording stays off the simulation thread

Each hook builds a tuple of values its thread already computed and calls
`RecordLog.append` (`eo_debug.record_log`): a length check and an append to a
bounded deque, with no lock and no thread wakeup (capacity and join timeout from
`config/runtime.json`; only the camera-metadata file, fed by three sender
workers, locks its counters). A writer thread per file polls every 10 ms, formats
the values with per-column format specs and writes the CSV, yielding the GIL
after every row so the simulation thread never waits behind a long formatting
run. A full deque drops the row and counts it; the recorder never raises into
the tower or at shutdown. Recording adds no Webots calls: the
frame FOV comes from the tower's cached FOV registry.

`ground_truth.csv` uses the same recorder: the scene queues raw floats and the
writer applies the same format specs as before, so the text is byte-identical to
the former formatting (`tests/test_debug_recording.py`). City cars and
pedestrians are read from Webots pose tracking, the same values without a request
per node and step (see the performance evidence). Plain `--truth` became lighter
too. Dropped truth rows still fail the scene's report at the end of a run.

## Truth timing rule

A camera frame captured at simulation time t (step k = t / step) matches truth as
follows (`eo_debug.TRUTH_TIMING_RULE = "target_row_k-1_pose_row_k"`):

| Truth columns | Row |
|---|---|
| Target `<id>_x/y/z_m`, yaw, pitch, bank, speed | k − 1 (8 ms earlier) |
| `vehicle_*`, `sensor_head_*` poses | k |

The scene Supervisor places targets after a step returns, so a placement appears
in the next rendered frame. The vehicle and sensor-head poses are physics
readbacks of the state the camera rendered and the tower's encoders read.

Measured with `tools/validation/check_truth_alignment.py` (2026-11-21, Ubuntu,
`single_drone`, tower in Manual and still while measuring). The tool finds the
drone in camera 1 and 3 frames against a per-pixel median background, projects
the truth target through the sensor-head pose and the configured camera mount at
row offsets −2..+2, and compares residuals after removing one bias per target
heading (a centroid offset along the flight direction would otherwise look like
a lag). Within a heading, the target's changing speed decides the offset.

| Evidence (`outputs/s03_truth_alignment_2`) | −2 | −1 | 0 | +1 | Continuous fit |
|---|---|---|---|---|---|
| Camera 1, 331 frames, residual RMS px | 0.593 | **0.565** | 0.590 | 0.661 | −0.97 steps |
| Camera 3 (aimed where the target slows), 150 frames, RMS px | 1.018 | **0.621** | 1.535 | 2.636 | −1.25 steps |
| Sensor-head yaw vs encoder pan, 837 panning steps, RMS mrad | 2.35 | 1.06 | **0.000** | 1.06 | — |

The constant difference between the target model's origin and its visual
centroid, which does not affect the row offset, was (0.18, 0.09) px on camera 1
and (−0.18, 1.81) px on camera 3 (about 0.4 mrad, roughly 1 cm at 25 m).
Rerun the check after changing the scene's step order or the camera pipeline:

```shell
python tools/validation/check_truth_alignment.py --output outputs/truth_alignment_1
```

It launches its own simulator (refusing if the tower ports are taken), takes
about 90 s and writes `alignment.json` with `matches_recorded_rule`.

## Performance evidence

Gate (owner rule): headless 60 s runs on Ubuntu, own simulator, recording off
and on alternated; no new deadline misses, p99 differences within the spread of
the two baseline runs, zero drops. `single_drone` ran with the operator station
tracking, so the controller ran on about 70 % of steps. Lateness is the scene
pacer's release lateness (`pacing.csv`); tower work is `controller_work_ms` in
`operator/controller_steps.csv`.

| Run (`outputs/s03_gate2_*`) | Lateness p50 / p99 / max ms | Steps > 8 ms late | Tower work p50 / p99 µs | Drops |
|---|---|---|---|---|
| single_drone off 1 | 0.001 / 8.456 / 10.3 | 156 | 145 / 1725 | — |
| single_drone on 1 | 0.001 / 8.492 / 15.6 | 168 | 157 / 1747 | 0 |
| single_drone off 2 | 0.001 / 8.355 / 11.7 | 145 | 147 / 1707 | — |
| single_drone on 2 | 0.001 / 8.407 / 22.4 | 150 | 157 / 1736 | 0 |
| single_drone plain `--truth` 1 | 0.001 / 8.429 / 17.1 | 159 | 151 / 1721 | — |
| single_drone plain `--truth` 2 | 0.001 / 8.517 / 10.4 | 169 | 150 / 1725 | — |
| moving_cars off 1 | 2.596 / 16.545 / 22.4 | 2314 | 70 / 1216 | — |
| moving_cars on 1 | 3.594 / 17.714 / 28.4 | 2685 | 75 / 1295 | 0 |
| moving_cars off 2 | 2.984 / 16.717 / 22.4 | 2415 | 70 / 1592 | — |
| moving_cars on 2 | 4.224 / 17.779 / 31.5 | 2757 | 75 / 1639 | 0 |
| moving_cars plain `--truth` 1 | 4.023 / 17.610 / 28.0 | 2674 | 76 / 378 | — |
| moving_cars plain `--truth` 2 | 4.722 / 19.619 / 27.8 | 2879 | 74 / 1659 | — |

No run had a pacing interruption, invalidation or full catch-up. Every recording
was complete (7500 step rows, 7501 truth rows, 4500 frame and metadata rows).
`RecordLog.append` cost 0.27–0.41 µs on average on the tower.

- **The tower recorder** costs about 6 µs per step at p50 (in-process benchmark:
  +6 µs p50, +26 µs p99 on the controller path) and adds no scene lateness:
  recording runs match plain `--truth` runs.
- **Truth itself** costs scene lateness in `moving_cars`, where the scene read 26
  Supervisor poses per step (5 cars, 6 pedestrians, vehicle and sensor head):
  about +1 ms lateness p50 and p99 against runs without truth, with or without
  the recorder. Truth readbacks predate the recorder; `--debug-tracking` turns
  them on by design. Since these runs, cars and pedestrians use Webots pose
  tracking (`enablePoseTracking`): their poses arrive with each step, the same
  values bit for bit (checked on a `moving_cars` run, 16 of 22 position columns
  moving), without 22 request round trips per step. The vehicle and sensor head
  keep direct requests, because the sensor head's tracked pose does not follow
  the physics.

Final `moving_cars` runs on the current code (`outputs/s03_gate4_*`, idle machine):

| Run | Lateness p50 / p99 / max ms | Steps > 8 ms late | Tower work p50 / p99 µs | Drops |
|---|---|---|---|---|
| moving_cars off 1 | 0.001 / 22.546 / 42.9 | 1590 | 71 / 1600 | — |
| moving_cars on 1 | 2.974 / 16.541 / 26.1 | 2381 | 74 / 1649 | 0 |
| moving_cars off 2 | 2.469 / 33.208 / 220.9 | 2267 | 71 / 1607 | — |
| moving_cars on 2 | 3.501 / 17.270 / 24.7 | 2617 | 76 / 1638 | 0 |

The gate is met: both recording runs have a lower lateness p99 than both
baselines, no run had an interruption, invalidation or full catch-up, and both
recordings are complete.

### Lateness by camera-cycle position

All three cameras render on the same step every 40 ms (`step_index % 5 == 0` in
`pacing.csv`). That step overruns the 8 ms budget and the next steps catch up, so
lateness is a sawtooth with a fixed shape. In `moving_cars` the step two after
the render step sits at the edge of catching up, and the overall median is that
step's lateness: it flips between about 0 and 3 ms with small render-time
differences. Overall p50 and p99 therefore look erratic between identical runs;
lateness per cycle position does not.

| Run | Lateness p50 by position 0 (render) / 1 / 2 / 3 / 4, ms | p99 by position, ms | Catch-up steps mean / p99 |
|---|---|---|---|
| single_drone off 1, 2 | 5.89, 5.78 / 0 / 0 / 0 / 0 | 9.2 / 2.8 / 0 / 0 / 0 | 1.30, 1.26 / 2 |
| single_drone plain `--truth` 1, 2 | 5.82, 5.85 / 0 / 0 / 0 / 0 | 9.2 / 3.0 / 0 / 0 / 0 | 1.29, 1.30 / 2 |
| single_drone on 1, 2 | 5.87, 5.96 / 0 / 0 / 0 / 0 | 9.1–9.2 / 2.9–3.1 / 0 / 0 / 0 | 1.31, 1.32 / 2 |
| moving_cars off 1 (gate4) | 9.92 / 6.07 / 0.57 / 0 / 0 | 27.8 / 25.0 / 20.1 / 15.5 / 9.9 | 3.06 / 24 |
| moving_cars off 2 (gate4) | 11.30 / 8.02 / 2.59 / 0 / 0 | 50.3 / 46.2 / 40.8 / 35.2 / 29.5 | 3.39 / 14 |
| moving_cars on 1 (gate4) | 11.67 / 8.43 / 3.11 / 0 / 0 | 18.0 / 18.2 / 12.8 / 7.2 / 1.9 | 3.20 / 9 |
| moving_cars on 2 (gate4) | 11.89 / 8.95 / 3.50 / 0 / 0 | 18.8 / 18.6 / 13.4 / 7.7 / 2.0 | 3.31 / 9 |

A step counts as caught up below 0.1 ms lateness; the first 25 steps are skipped.
`single_drone` (`s03_gate2_*`) shows no recording effect at any position. In
`moving_cars` with the final code, recording plus truth puts the render step's
median 0.4–0.6 ms above the slower baseline, inside the baselines' 1.4 ms spread,
and the step two after it absorbs that time; the last two steps stay on time,
catch-up length stays within the baselines (about 3.1–3.4 steps), and every
position's p99 is below both baselines (whose p99 includes one 221 ms machine
stall in off 2). Before pose tracking (`s03_gate2_*`), truth added 0.6–0.9 ms
to the render step with or without the recorder.

A first version used `queue.Queue` (a lock and a writer wakeup per append) and
missed the gate on `single_drone` lateness p99; the lock-free deque that the
writer polls, and a cheaper PID `diagnostics()`, fixed that.
