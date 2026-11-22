# Tracking debug recording

`--debug-tracking` records what an offline analysis needs to check a tracking run
link by link against simulator truth: the target and tower truth, every tracker
packet the tower handled, every camera frame's FOV, and the track controller's
inputs, outputs and diagnostics on every physics step. It tells tracker faults
(wrong FOV or camera model, timestamps, feedforward, noise, wrong target) apart
from tower faults (controller tuning, saturation, motor lag).

Truth never reaches the control path. It is written to files and read only after
the run. This page covers the recording, the [analysis](#analysis)
(`scripts/analyze_tracking.py`) and its [HTML report](#report); the
[how-to](../how-to/debug-tracking.md) walks through a session.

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

`loop_model` is the controller's `loop_model()` at startup, validated against the
[contract](track-controller.md#loop-model) (null when it provides none), and
`loop_model_error` the reason when it failed. The launcher's `run.json` records
`track_controller`: the class, its settings file and whether it came from the
command line or `config/tracking_control.json`.

### Truth files

With truth on, the scene also writes:

- `<run>/truth_targets.json` (`schema_version` 1, written at startup): for each
  truth target its `id`, `class` (`fleet`, `traffic`, `pedestrian`), `pose`
  (`yaw_pitch_bank` or `yaw`), node `type` and an axis-aligned box in the
  target's frame (`bounds_min_m`, `bounds_max_m`). The box is read from the real
  asset through the Supervisor: collision shapes first, else visual geometry when
  every visual part is readable (`source` says which; `visual` and `collision`
  keep both). Example sizes: city cars 4.5 x 1.8 x 1.6 m, pedestrians 1.84 m
  tall, the Mavic about 0.47 x 0.54 m.
- `ground_truth_rows` and `ground_truth_complete` lines in `scene_summary.txt`:
  the analysis refuses truth the scene did not report complete.
- `<id>_readback_*` columns in `ground_truth.csv`: each fleet target's
  pose-tracked readback next to its commanded pose (they tie the readback timing
  to the image-measured commanded timing; see below).

Traffic truth covers SUMO slots 0..maxVehicles-1, read from the world's
SumoInterface: Webots' SUMO interface registers only those slots and never moves
the others. A free slot is parked at x = 10000 m; the analysis treats it as
absent, and a jump faster than the class can move (a slot given to a new car, a
pedestrian restarting its path) as a respawn.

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
follows (`eo_debug.TRUTH_TIMING_RULE = "target_row_k-1_pose_row_k"`, per class in
`eo_debug.TRUTH_TARGET_ROW_OFFSET_BY_CLASS`):

| Truth columns | Row |
|---|---|
| Fleet target `<id>_x/y/z_m`, yaw, pitch, bank, speed (commanded) | k − 1 (8 ms earlier) |
| `vehicle_*`, `sensor_head_*` poses (readbacks) | k |
| City cars `sumo_vehicle<i>_*` and pedestrians `pedestrian<i>_*` (readbacks) | k |

The scene Supervisor places targets after a step returns, so a placement appears
in the next rendered frame. The vehicle and sensor-head poses are physics
readbacks of the state the camera rendered and the tower's encoders read.

Cars and pedestrians are pose-tracked readbacks, the pose Webots reports after
the step. Imaging them could not decide their offset (cars move along the line of
sight from the tower, queue beside it and do not fit camera 3's view), so the
rule was carried over exactly instead: the scene records the drone's readback
next to its commanded pose, and in `outputs/s04_truth_alignment_readback_1`
(2026-11-22) the readback at row k equals the commanded pose at row k − 1 within
the truth file's 0.5 µm rounding over 8163 moving steps (27 mm per step), with
every other offset at least 27 mm off. Frame k shows commanded row k − 1, so it
shows readback row k: offset 0. The same run reproduced the image rule (cameras 1
and 3: −1; head: 0). `check_truth_alignment.py` reports this as
`readback_target_offset_steps`.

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

## Analysis

```shell
python scripts/analyze_tracking.py RUN_DIR [--target ID] [--config PATH] [--force] [--no-html]
```

`RUN_DIR` is the `--output` of a `--debug-tracking` run. The analysis runs fully
offline (NumPy only) and writes `RUN_DIR/tracking_analysis/`, refusing to replace
an existing one without `--force`:

| File | Content |
|---|---|
| `findings.json` | `schema_version` 1: `run`, `verdict`, ranked `findings`, `metrics`, `skipped_checks` (each with its reason), `notes`, the configuration and its SHA-256 |
| `signals.csv` | One row per tower step: mode, tracked target, true error (deg and px), the held measurement's error, the controller's compensated error, age, joint angles, controller output, commanded and measured rates |
| `measurements.csv` | One row per tracker measurement: frame, claimed/actual/metadata FOV, outcome, reported bearing and feedforward, assigned target and its true bearing |
| `summary.txt` | The console summary |
| `report.html` | The [report](#report): verdict, findings and interactive charts in one file that opens offline (`--no-html` skips it) |

It works for any tracker and any controller. Controller depth comes only from the
optional hooks: diagnostics named `error_pan`/`error_tilt` (rad),
`saturated` (0/1) and `deadband_pan`/`deadband_tilt` (0/1), and `loop_model()`.
A check without its inputs is skipped with the reason, never guessed.

### Refused runs

Not a `--debug-tracking` run; a missing file; a recording still running or with
`recording.complete` not true (drops, writer errors, diagnostics length
mismatches); CSV row counts that differ from the recorder's written counts; truth
the scene did not report complete; truth rows that are not one per step; a run
without `truth_targets.json`. `--target` must name a truth target.

### Truth and association

True bearings use the camera pose from the sensor-head truth and the recorded
frame tree, the [EOM2 convention](protocols.md) (`ax = atan2(-y, x)`,
`ay = atan2(-z, x)` in camera axes) and the timing rule above, at the frame's
capture time from `frames.csv`. The target point is the centre of the target's
box from `truth_targets.json`. The true line-of-sight rate (the quantity a
tracker's feedforward estimates) takes the lines of sight at the previous and
current frame, both in the current camera axes, so the camera's rotation is
removed.

Association: Viterbi over each continuous track (a gap longer than
`max_measurement_age_s` starts a new one), costing the pixel distance to each
target over its projected size plus a switch cost. A per-camera correction
`tan(reported) = k tan(true) + c` then removes scale and bias faults (accepted
only for a plausible tracker geometry: 0.2 <= |k| <= 5, significantly non-zero, and
k only when the true bearing's spread is at least the target's projected
half-size), and a second pass adds a "none" state: a target's gate is its
projected half-size plus `gate_margin_px` plus `gate_sigma` times the fitted noise.
The tracked target is the one followed most, or `--target`.

### Checks

| Link | Finding ids | Method |
|---|---|---|
| Tracker geometry | `tracker.fov_scale`, `tracker.axis_scale_mismatch`, `tracker.bias`, `tracker.sign_flip`, `tracker.noise` | Per axis, robust (Tukey) least squares of `tan(reported) = k tan(true) - k L d/dt tan(true) + c`; the rate term keeps a reporting lag out of k. FOV used = `2 atan(k_x tan(FOV/2))`. `k_y/k_x` hints: W/H means image height used with the horizontal FOV. Bias px = f c, split into a pixel constant and a 1/range target-point part when range varies by 20 % or more. k < 0 is a sign flip. Noise is the robust residual std in px. k is judged only when the true bearing's spread is at least the target's projected half-size |
| Tracker identity | `tracker.wrong_target`, `tracker.target_switch` | Association: reports near no target (with the nearest target and its distance), a forced `--target` not followed, switches persisting `min_switch_frames` |
| Tracker timing | `tracker.capture_time_mismatch`, `tracker.fov_claim_mismatch`, `simulator.metadata_fov_stale`, `tracker.latency_high`, `tracker.lag` | Claimed capture time against the frame's (exact). Claimed FOV against the frame's actual FOV and the metadata FOV as sent: equal to stale metadata is the simulator's, otherwise the tracker's. Latency = receive minus capture (p95, block bootstrap). Lag L from the geometry fit's rate term |
| Tracker velocity | `tracker.ff_units`, `tracker.ff_scale`, `tracker.ff_sign`, `tracker.ff_lag`, `tracker.ff_camera_rotation` | Robust least squares of the reported feedforward on the true line-of-sight rate, its derivative (lag) and the camera's apparent rotation rate from truth. A ratio near 1/57.3 is rad/s sent as deg/s, near f pi/180 px/s. Rotation left in is judged only from rotation independent of the target (operator slews, acquisition); while the camera follows the target the two are collinear |
| Tracker input | `tracker.refusals` | Refused tracker packets plus undecodable datagrams (`operator/diagnostics.csv`), Wilson interval |
| Simulator | `simulator.gyro_mismatch`, `simulator.encoder_mismatch` | Payload gyro against the sensor head's truth angular velocity (scale and bias, best lag 0..2 steps); encoder angles through the frame tree against the truth head attitude (median mrad) |
| Controller (any) | `controller.wrong_direction`, `controller.errors`, `controller.slow_call`, `controller.reset_storm` | Direction: at each new measurement, the change of the demanded bearing rate against the change of the error (held error plus the camera's rotation since capture), with the feedforward and vehicle-rotation changes as regressors; a stabilising controller is negative. Errors and refused outputs from `operator_summary.json`; call time p99 against the step; resets per tracking minute |
| Controller (hooks) | `controller.compensation_error`, `controller.saturation`, `controller.deadband_limit_cycle` | `error_pan/tilt` against the true error now mapped through the tracker's fitted geometry, without the tracker's own feedforward error times age and (without gyro compensation) without the camera rotation since capture; RMS beyond the tracker noise. `saturated` share of calls. Deadband: settled error excursion ((p95 - p5)/2) between 0.5 and 2 times `deadband_px`, at least the oscillation warning, inside the deadband on most calls |
| Motors | `motors.lag`, `motors.gain`, `motors.saturation` | Commanded (after safety) against measured joint rate: grid of pure delay (whole steps) and first-order time constant with least-squares gain; intervals from the four quarters of the run. A healthy plant shows one step of delay. Share of tracking steps at the motor envelope |
| Outcome | `outcome.oscillation`, `outcome.steady_offset`, `outcome.slow_settling` | True error during TRACKER, in px. Welch spectrum (Hann, linear trend removed) over windows of three cycles of `oscillation_min_hz`; only a genuine peak counts, sustained when the band-passed peak ratio is at least `sustained_decay_ratio`, confirmed by two windows. Steady offset = median after settling. Settling ends when the error's 2 s envelope enters the band around its settled value |
| Loop | `loop.low_phase_margin`, `loop.tracker_gain_destabilizes` | From `loop_model()`: per axis, the controller exactly in discrete time (PID as `TrackingPid` computes it, or the given transfer function), a zero-order-hold plant (identified motor gain, time constant and fractional delay, integrator) and the tracker scale k with a measurement delay: with gyro compensation 0..1 step (own motion is fed back through the gyro), otherwise the measured age. Phase margin at gain crossover; closed-loop poles. Low margin with an ideal tracker (k = 1) is the controller or plant; adequate ideal but low measured margin is the tracker scale |

### Grading and verdict

Severity is the effect's size against `config/tracking_analysis.json`
(engineering tolerances only; strict schema). Confidence comes from the effect's
confidence interval (fit standard errors, block bootstrap, Wilson intervals):
high when the whole interval is past the warning level with at least
`min_samples` samples, medium when the estimate is past it and the interval is
narrow, low otherwise. Findings rank by severity times confidence; ties put
causes before symptoms (saturation and outcome findings), then follow the link
order. The verdict names the top problem as "Most likely cause: ...", never a
symptom (a symptom adds "It shows as: ..."), or says "No problem found" with the
key metrics. A run whose reports match no truth target says so.

### Limitations

- The target point is the centre of the target's box. A tracker locked off that
  point (a box acquired off-centre, a visual centroid elsewhere) shows as a bias;
  at a constant range the analysis cannot tell a principal-point offset from a
  target-point offset.
- While the tower follows the target closely, the true bearing barely changes:
  bearing scale, lag and feedforward camera rotation are then not measurable and
  are skipped. A run with operator slews or re-acquisitions measures them.
- The loop model is linear and near boresight; rate and acceleration limits, the
  deadband and the integral clamp are ignored, and the measurement is treated as
  updated every step.
- Truth uses the measured timing rule; rerun `check_truth_alignment.py` after
  changing the scene's step order or the camera pipeline.

### Synthetic validation

`tests/test_tracking_analysis.py` builds 30 s closed-loop runs at test time
(`tests/synthetic_tracking_run.py`: the real `TrackingPid` or example controller,
the real recorders and truth writers, a tracker, motor and sensor model with
injectable faults). Each finding id has a fault that makes it the top finding of
its link, with the injected size recovered (for example 52 deg FOV estimated as
52.00 deg, a 120 ms reporting lag as 112 ms, a 120 ms motor time constant as
120 ms), and clean runs with the default PID and the example controller have no
finding.

## Report

`report.html` is one self-contained file: the vendored
[Apache ECharts](../../third_party/echarts/README.md) 6.1.0, the page's own CSS
and script, and the run's data as JSON are all inside it. It references no other
file, font or network address, so it opens offline in any modern browser and can
be mailed or archived on its own. It needs JavaScript; `summary.txt` and
`findings.json` next to it hold the same results as text.

Top to bottom: the run (world, duration, timing profile, controller, loop-model
source, tracked target, recording health, analysis version); the verdict, coloured
by status with an icon and a word (problem, warnings only, no problem found, not
tracked); one card per finding in rank order with its severity and confidence,
claim, evidence table (units from the key suffix: `_px`, `_deg`, `_s`, `_hz`,
`_mrad`, `_rad_s`, `_per_s`, ...) and one "Show in chart" button per chart id;
the skipped checks with their reasons and the notes; then the charts by link
(outcome, tracker, simulator sensors, controller, motors, loop model, with the
capture-time/FOV honesty table and the loop-model table); a footer with the
regenerate command.

Interaction:

- Every time chart shares the run's time axis. Dragging or scrolling in one, or
  moving the bar fixed at the bottom of the page, zooms all of them; "Reset zoom"
  restores the whole run. Histograms, scatter plots, the spectrum and the
  frequency response keep their own axes.
- "Show in chart" scrolls to the chart. When the finding has an evidence
  `time_window_s` (`[start, end]`, simulation seconds) and the chart is a time
  chart, it also zooms every time chart around that window (25 % margin) and
  shades it.
- Tooltips give units; legend entries hide and show series; the two axes of a
  quantity use different colours and line styles (x solid, y dashed).
- Light and dark follow the system setting; the button at the top switches them
  for this file (remembered by the browser) and redraws every chart.

A 60 s run is drawn at full resolution (about 3.7-4.1 MB). A series with more than
10 000 finite points (80 s of 8 ms steps) is thinned for display with
largest-triangle-three-buckets: each unbroken stretch keeps its first and last
point and its minimum and maximum, gaps stay gaps, and the chart and footer say
which charts were thinned. Scatter plots keep at most 4000 evenly spaced points.
The CSV files always hold every sample.

A chart whose inputs the run lacks shows a card with the reason (for example the
example controller has no diagnostics and no `loop_model()`). The ids are stable:
a finding's `charts` names them, `eo_debug.analysis.findings.CHART_IDS` lists
them, and each chart card is the element `card-<id>`.

| Section | Chart id | Shows | Findings |
|---|---|---|---|
| Outcome | `true_error_timeseries` | True error x/y (px) on every TRACKER step; TRACKER mode shaded; controller resets and authority changes as vertical lines | `outcome.slow_settling`, `outcome.steady_offset`, `outcome.oscillation`, `controller.deadband_limit_cycle` |
| Outcome | `true_error_spectrum` | Welch spectrum of the true error (px²/Hz) over the oscillation's segment (else the longest), with markers for the observed oscillation and the loop model's crossover and least-damped mode | `outcome.oscillation` |
| Tracker | `bearing_timeseries` | Reported against true bearing (deg) per measurement, one panel per axis | `tracker.lag` |
| Tracker | `tracker_geometry_x`, `tracker_geometry_y` | tan(reported) against tan(true) in px from the image centre for the fitted camera group, with the fit line, the identity line, the fit and the implied FOV | `tracker.fov_scale`, `tracker.axis_scale_mismatch`, `tracker.bias`, `tracker.sign_flip`, `tracker.noise` |
| Tracker | `tracker_residuals` | Histogram of the residuals around the geometry fit (px) | — |
| Tracker | `latency_histogram` | Receive minus capture time (ms), with the p95 and the warning level | `tracker.latency_high` |
| Tracker | `capture_time_errors` | Claimed minus frame capture time (ms) per measurement | `tracker.capture_time_mismatch` |
| Tracker | `fov_timeline` | Claimed, frame (actual) and metadata FOV (deg) | `tracker.fov_claim_mismatch`, `simulator.metadata_fov_stale` |
| Tracker | `association_timeline` | The truth target each measurement was associated with, or none; switches as lines | `tracker.wrong_target`, `tracker.target_switch` |
| Tracker | `feedforward_vs_true` | Reported feedforward against the true line-of-sight rate (deg/s), one panel per axis | `tracker.ff_units`, `tracker.ff_scale`, `tracker.ff_sign`, `tracker.ff_lag`, `tracker.ff_camera_rotation` |
| Tracker | `refusals_timeline` | Refused tracker packets and undecodable datagrams over time, by reason | `tracker.refusals` |
| Simulator | `gyro_vs_truth` | Payload gyro against the sensor head's true angular velocity (rad/s) at the fitted lag, one panel per IMU axis | `simulator.gyro_mismatch` |
| Simulator | `encoder_vs_truth` | Angle between the encoder-implied and the true sensor-head attitude (mrad) | `simulator.encoder_mismatch` |
| Controller | `controller_output` | True error (deg) and the controller's demanded rates (deg/s, before the safety layer) in two panels | — |
| Controller | `controller_terms` | Default PID: proportional, integral, derivative, feedforward and vehicle-rotation terms stacked per axis, the final output as a line, saturation shaded; other controllers: their numeric diagnostics | `controller.saturation`, `controller.deadband_limit_cycle` |
| Controller | `compensation_error` | The controller's age-compensated error minus the truth-based ideal (px) | `controller.compensation_error` |
| Controller | `controller_direction` | Demanded-rate change against error change at each new measurement, with the fitted slopes | `controller.wrong_direction` |
| Controller | `controller_call_time` | Histogram of controller call time (µs), with the p99 | `controller.slow_call` |
| Controller | `controller_events` | Controller resets over time by reason; error counts (no times are recorded for errors) | `controller.reset_storm`, `controller.errors` |
| Motors | `motor_response` | Commanded (after safety) and measured joint rate with the fitted delay + first-order model (deg/s), per axis | `motors.lag`, `motors.gain`, `motors.saturation` |
| Loop | `loop_bode` | Open-loop magnitude (dB) and phase (deg) of the loop model, ideal and measured tracker scale, per axis, with the crossovers; the loop-model table below gives crossover, phase margin, stability and least-damped mode for each delay case | `loop.low_phase_margin`, `loop.tracker_gain_destabilizes` |

`findings.json` stays at `schema_version` 1; the report added these optional
fields:

- `run`: `timing_profile`, `duration_s`, `recording` (`complete`, `dropped`,
  `dropped_by_recorder`) and `analysis_version`.
- `evidence.time_window_s` on findings that happen at a place in time:
  `outcome.slow_settling` (the slowest acquisition until 2 s after it settled),
  `outcome.steady_offset` and `controller.deadband_limit_cycle` (the settled
  span), `outcome.oscillation` (its segment), `tracker.wrong_target` (reports near
  no target), `tracker.target_switch` (the first switch ± 1 s), the capture-time,
  FOV-claim and stale-metadata mismatches, `tracker.refusals`,
  `controller.reset_storm`, `controller.saturation` and `motors.saturation`
  (first to last occurrence). Fits over the whole run have none.

If `third_party/echarts/echarts.min.js` is missing, the analysis still writes
everything else and adds the note "report.html not written: ...".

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

### Session 04 truth changes

Fleet readback columns and truth for SUMO slots 0..maxVehicles-1 (10 in
`moving_cars`, previously 0..4) add one pose-tracked read per slot and step. A
pose-tracked `getPose` is still a Supervisor message of about 14 µs in Webots
R2025a (36 µs untracked; `getTime` 0.11 µs), so reading all 30 pool slots cost
0.4 ms per step and stopped `moving_cars` catching up after its render steps; the
slots SUMO cannot use are therefore not read. Final `moving_cars` 60 s
`--debug-tracking` runs (`outputs/s04_gate_moving_cars_on_5`, `_6`) against a
same-day baseline without recording (`s04_gate_moving_cars_off_1`) and the
session 03 recording runs:

| Run | Lateness p50 by position 0 / 1 / 2 / 3 / 4, ms | p99 by position, ms | Catch-up mean / p99 |
|---|---|---|---|
| off (same day) | 12.01 / 8.91 / 3.46 / 0 / 0 | 18.0 / 18.2 / 12.8 / 7.4 / 1.7 | 3.24 / 9 |
| session 03 on 1, 2 (gate4) | 11.67–11.89 / 8.43–8.95 / 3.11–3.50 / 0 / 0 | 18.0–18.7 / 18.0–18.6 / 12.8–13.3 / 7.2–7.6 / 1.6–1.8 | 3.14–3.31 / 9 |
| session 04 on 5, 6 | 12.49–12.65 / 9.55–9.65 / 4.38–4.52 / 0 / 0 | 19.7–20.9 / 18.8–19.2 / 13.6–14.4 / 8.2–9.3 / 2.8–4.0 | 3.52–3.94 / 9–19 |

The cost (about +0.7 ms at the render step and +1 ms at position 2; positions 3
and 4 still caught up) was accepted by the owner. `single_drone` runs show no
change at any position.

