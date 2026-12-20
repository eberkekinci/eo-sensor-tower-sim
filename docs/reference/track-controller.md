# Track controller API

The tower turns tracker measurements into pan/tilt joint-rate demands with a
**track controller**. It runs inside the tower process, never over the network.
The default is the PID described in [tracking control §7](tracking-control.md#7-actual-pid-shaping-saturation-and-resets).
You can replace it by subclassing `TrackController` and naming your class in
configuration. No project file needs editing. The safety layer stays downstream
of every controller and cannot be bypassed. [Write a custom controller](../how-to/custom-controller.md)
walks through it.

```text
tracker ─EOM2─► tower: validation, authority, offsets, expiry
                      │ ControlInput (every physics step while tracking)
                      ▼
                track controller ── (pan, tilt) rad/s ──► output check ──► safety layer ──► motors
```

## Selecting a controller

`config/tracking_control.json` names the class and its settings file:

```json
"controller": {"class": "pid", "settings": "config/controllers/pid.json"}
```

| Key | Meaning |
|---|---|
| `class` | `pid` (alias for `eo_tracking.pid:TrackingPid`) or `module:Class`. The module must be importable from this checkout's environment, and the class must be a subclass of `eo_tracking.controller.TrackController` (not the base class itself). |
| `settings` | Project-relative path to a JSON object. It is passed unchanged to your controller as `setup.settings`. |

The run preflight (`scripts/run_example.py`, `scripts/preflight.py run`) imports
and constructs the controller once with the real camera models and motor limits.
A bad class, a missing or invalid settings file, or a constructor that raises
fails there, before Webots starts. The tower constructs it again at startup and
reports the class as `module:Class` in its startup line, the OP1 status field
`controller` and the manual console's ERROR row.

For one run, the launcher can choose another controller without editing the
configuration:

```shell
python scripts/run_example.py single_drone --track-controller eo_tracking.example_controller:ProportionalController --track-controller-settings config/controllers/example_proportional.json
```

`--track-controller` takes `pid` or `module:Class`; a class other than the
configured one needs `--track-controller-settings` (a JSON file, relative to the
current directory or absolute). The preflight checks the choice before Webots
starts, the tower receives it through `EO_TRACK_CONTROLLER` and
`EO_TRACK_CONTROLLER_SETTINGS`, and the launcher's `run.json` records it under
`track_controller` with its source.

## Base class

```python
from eo_tracking.controller import TrackController, ControllerStatus, ResetEvent

class TrackController:
    DIAGNOSTIC_FIELDS: tuple[str, ...] = ()
    def __init__(self, setup: ControllerSetup) -> None   # stores self.setup
    def update(self, inp: ControlInput) -> tuple[float, float]   # required
    def reset(self, event: ResetEvent) -> None                   # required
    def status(self) -> ControllerStatus | None                  # optional, default None
    def diagnostics(self) -> Sequence[float]                     # optional, default ()
    def loop_model(self) -> Mapping[str, Any] | None             # optional, default None
```

Call `super().__init__(setup)` and validate your settings in `__init__`. Raise
`ValueError` with a clear message for bad settings. Any other exception from the
constructor is reported as `failed to start: <Type>: <message>`.

The base class also exposes the geometry and latency helpers the default PID
uses, as static methods: `ray_from_angles`, `angles_from_ray`, `camera_rotation`,
`apparent_rates`, `joint_jacobian` and `solve_rates`. They are the same functions
as in `eo_tracking.motion`; [tracking control §1](tracking-control.md#1-module-apis-and-boundaries)
lists their signatures.

### ControllerSetup (given once)

| Field | Meaning |
|---|---|
| `settings` | Read-only mapping: your settings JSON object |
| `tracking` | `TrackingConfig`: shared settings such as `gyro_max_gap_s`, `max_measurement_age_s`, offsets and the `controller` choice |
| `step_s` | Physics step in seconds (0.008 by default) |
| `cameras` | `{camera_id: CameraModel(camera_id, width_px, height_px)}` for cameras 1–3 |
| `motor_max_rate_rad_s` | `(pan, tilt)` motor rate envelope from the tower type in `config/towers.yaml` |

### ControlInput (every step while tracking)

| Field | Units / meaning |
|---|---|
| `now_s`, `dt_s` | Simulation time of this step and time since the previous step, s |
| `measurement` | The current `TrackingMeasurement`, already validated by the tower ([EOM2 fields](protocols.md#eom2-captured-frame-measurements)). Its bearing is from the capture time `sim_time_ns`, so it is older than `now_s` |
| `joint_positions_rad` | `(pan, tilt)` joint angles now; pan positive left, tilt positive down |
| `joint_rates_rad_s` | `(pan, tilt)` from differenced joint positions |
| `gyro` | Payload gyro history, oldest first: `GyroPoint(seq, sim_time_ns, angular_rate_rad_s)` in the camera frame |
| `desired_angles_rad` | The operator's image offset as a bearing setpoint, `(x, y)` image angles. The default PID drives `bearing - desired` to zero |
| `camera` | `CameraModel` of the measurement's camera |
| `limit_shape` | `limit_shape((pan, tilt)) -> (pan, tilt)`: the joint-limit shaping the safety layer will apply, for anti-windup or saturation checks. You do not need to call it; the safety layer shapes your output anyway |

Measurement bearings are degrees from the optical center, x positive right and
y positive down ([EOM2 fields](protocols.md#eom2-captured-frame-measurements));
joint frames and signs are in [frames and units](frames-and-units.md). The
helpers work in radians.
Measurement feedforward is in deg/s and only meaningful when
`feedforward_valid` is true. When `gyro_enabled` is true and the history covers
the capture-to-now interval, `camera_rotation` propagates the captured bearing
to now. Latency compensation (gyro propagation, feedforward × age) is your
controller's job; the default PID's version is in tracking control §6–7.

### Return value

`update` returns `(pan, tilt)` joint-rate demands in rad/s, positive pan left,
positive tilt down. The tower submits them as a movement command; the safety
layer then applies joint-limit shaping, timeout decay and STOP barriers.

## When the tower calls you

`update` runs on the simulation thread **every physics step** (8 ms by default)
while the tower is in TRACKER mode and holds a fresh, unexpired measurement. It
also runs on steps without a new measurement, with the last one; check
`measurement.seq` if you need to know. The tower adds no time limit. A slow
controller slows the simulation: keeping `update` fast is your responsibility.
Do not block, write files or touch the network there.

`reset(event)` is called at these points:

| `ResetEvent` | When |
|---|---|
| `NEW_SOURCE` | First measurement, or the camera, FOV or gyro flag changed (zoom changes FOV on every new zoom step) |
| `SETPOINT_CHANGED` | The operator's image offset changed. The default PID keeps its last output so acceleration limiting stays continuous |
| `STOPPED` | Clear or loss, STOP, an authority change, a projection failure or any controller fault |
| `EXPIRED` | The held measurement became older than `max_measurement_age_s` or the command timeout |

## Errors and refused output

The tower never crashes on a bad controller. Each fault stops the tower (a STOP
command), counts and posts a console notice; the tower keeps running and the
next valid measurement can resume tracking.

| Fault | Tower response | Counter |
|---|---|---|
| `update` raises `ValueError` | STOP, notice with the message (meant for "projection unavailable", such as a gyro gap or a near-singular Jacobian) | `projection_unavailable` |
| `update` raises any other exception | STOP, notice naming the exception type | `controller_errors` |
| Output is not a 2-element tuple/list of finite numbers, or is outside the motor rate range `[min, max]` of the tower type in `config/towers.yaml` | Never submitted; STOP and notice | `controller_output_refused` |
| `reset` raises | Counted and noticed; when tracking, the tower still stops | `controller_errors` |
| `status` raises or returns something invalid | Status reports null; tracking continues | `controller_errors` |

Booleans are not accepted as rates. The output check uses the same envelope as
the safety layer, so a refused output would also have been rejected there. Rates
inside the envelope are not clamped further by the tower except by joint-limit
shaping, timeout decay and STOP in the safety layer. Clamp to your own caps.

## Status and diagnostics

`status()` returns `ControllerStatus(error_rad=(x, y), saturated=bool)` or None.
The tower calls it after each update and reset. It fills the OP1 status fields
`tracking_error_deg` and `pid_saturated` (null when None) and the `error_rad` and
`saturated` columns of `operator/tracking_pid.json`. `error_rad` must be two finite
floats; `saturated` must be a bool.

`DIAGNOSTIC_FIELDS` names the values `diagnostics()` returns, in order. The
default PID returns 21 values: per axis the P, I, D, filtered-feedforward and
vehicle-rate contributions to the image-angle demand (rad/s), the residual after
compensation and offset before the deadband (rad), the raw, shaped and final
joint rates (rad/s) and a deadband flag, then a saturation flag (flags are 1.0 or
0.0). Diagnostics are read only in debug runs.

The [tracking analyser](tracking-debug.md#analysis) uses three diagnostic names
when a controller provides them: `error_pan`/`error_tilt` (the error it acted on,
rad, for `controller.compensation_error`), `saturated` (1.0/0.0, for
`controller.saturation`) and `deadband_pan`/`deadband_tilt` (1.0/0.0 inside the
deadband, for `controller.deadband_limit_cycle`). Other names are recorded but
not interpreted.

### Loop model

`loop_model()` returns None or a mapping the tower records in the debug
`run.json` at startup, after `eo_tracking.controller.validate_loop_model` checks
it (a failure is recorded as `loop_model_error`, never raised into the tower).
Both types describe, per axis, the map from the bearing error e (rad, image
angles after compensation and offset) to the demanded bearing rate u (rad/s),
sampled every `step_s`. A stabilising controller pushes against the error, so its
DC sign is negative.

| `type` | Keys | Meaning |
|---|---|---|
| `pid` | `step_s`, `kp`, `ki`, `kd` (pan, tilt pairs), `derivative_filter_s`; optional `integral_limit_rad_s`, `feedforward_filter_s`, `max_rate_rad_s`, `max_acceleration_rad_s2`, `deadband_px` | u = -(kp e + I + kd D), I[n] = I[n-1] + ki e[n] step_s, D[n] = D[n-1] + a((e[n] - e[n-1])/step_s - D[n-1]), a = step_s/(derivative_filter_s + step_s) |
| `linear` | `step_s`, `axes`: two objects with `num` and `den` | sum(den[j] u[n-j]) = sum(num[i] e[n-i]), powers of z^-1, den[0] != 0, at most 32 coefficients each |

The default PID returns the `pid` type with all optional keys. The analyser uses
the model for the loop findings and the deadband for the deadband check; runs
recorded before the model existed rebuild the controller offline from `run.json`.

## Shipped controllers

| Class | Settings | Purpose |
|---|---|---|
| `eo_tracking.pid:TrackingPid` (`pid`) | [config/controllers/pid.json](configuration.md#configcontrollerspidjson) | Default. Bit-identical to the PID before the controller became swappable; [tracking control §7](tracking-control.md#7-actual-pid-shaping-saturation-and-resets) |
| `eo_tracking.example_controller:ProportionalController` | [config/controllers/example_proportional.json](configuration.md#configcontrollersexample_proportionaljson) | Teaching example: proportional on the predicted bearing plus feedforward, clamped to its caps. Not tuned for production |

## Tests

```shell
python -m unittest discover -s tests -p "test_track_controller*.py" -v
python -m unittest discover -s tests -p test_example_controller.py -v
```

`test_track_controller_golden.py` replays deterministic scenarios through the
tower and compares them with outputs recorded from the PID before the refactor
(`tests/data/track_controller_golden.json`). The goldens were recorded on Linux,
where the comparison is exact, bit for bit. Other platforms' C maths libraries
may round `sin`, `cos`, `tan`, `atan` and `atan2` differently in the last bit,
so there floats must agree within 1e-12 absolute or 1e-9 relative, and
everything else (integers, booleans, strings, nulls) exactly.
