# Oracle tracker

A debug tracker that knows where the target really is. It reads live simulator
truth (the debug `scene_truth` stream) and sends perfect EOM2 measurements to the
tower, or measurements with one deliberate fault. Use it to find out whether a
tracking problem is on the tracker side or the tower side (the *swap test*), and
to reproduce a suspected tracker fault.

It drives the tower only the way any tracker does: measurements to the tracker
port, through validation, authority and the safety layer. It never commands
motor rates, and the tower never sees the truth it reads.

## Run it

Start the simulator with the truth stream (it implies `--debug-tracking`):

```shell
python scripts/run_example.py single_drone --truth-stream --headless --quit --duration 50 --output outputs/oracle_run_01
```

When the simulator has started, in a second terminal:

```shell
python scripts/run_oracle_tracker.py --camera 1 --seconds 40 --output outputs/oracle_run_01/oracle
```

Then analyse the run as usual (`python scripts/analyze_tracking.py outputs/oracle_run_01`).
Writing the oracle's output inside the run directory (`RUN_DIR/oracle`) lets
`analyze_tracking.py OTHER_RUN --compare RUN_DIR` name this run as the oracle.

| Argument | Meaning |
|---|---|
| `--camera {1,2,3}` | The camera whose frames it measures (default 1); with more than one tower, the oracle drives the tower that carries it (its truth copy, frames and tracker port) |
| `--target ID` | The truth target to follow (default: the only fleet target; ids are in the run's `truth_targets.json`) |
| `--seconds N` | Wall seconds after the first frame (it also stops when the simulator stops sending) |
| `--output DIR` | A new directory for `oracle_run.json` and `oracle_measurements.csv` |
| `--fault NAME=VALUE` | One injected fault, repeatable (below) |
| `--seed N` | Seed for noise and drops |

Per camera frame it takes the target's true bearing at the frame's capture time
(the centre of the target's box, with the truth timing rule) and the true
line-of-sight rate with the camera's rotation removed, both from the offline
analyser's own code. It sends the frame's honest capture time, frame sequence and
FOV, `tracking_valid` while the target's centre is in front of the camera and
inside the image, the true rate as valid feedforward (from the second frame on),
and `gyro_enabled`. When the target leaves the image it sends one clear
(`tracking_valid` false).

## Faults

| Fault | Effect | The analyser should name |
|---|---|---|
| `fov_deg=V` or `fov_scale=K` | Converts pixels to angles with FOV V (or K times the actual FOV) | `tracker.fov_scale` |
| `vertical_uses_height=1` | Vertical focal length from the image height instead of its width | `tracker.axis_scale_mismatch` |
| `bias_px=X,Y` | Constant pixel offset | `tracker.bias` |
| `noise_px=S` | Gaussian pixel noise, S px per axis | `tracker.noise` |
| `flip=x` or `flip=y` | Sign flip of that axis | `tracker.sign_flip` |
| `capture_shift_ms=D` | Claims a capture time D ms off the frame's (use a negative D: a claim in the future is refused by the tower) | `tracker.capture_time_mismatch` |
| `extra_latency_ms=D` | Sends D ms late with honest stamps (keep it below the tower's 160 ms age limit) | `tracker.latency_high` |
| `drop_fraction=P` | Drops each measurement with probability P | no tracker finding; `metrics.input_health.measurement_coverage` near 1 - P |
| `ff_units=rad` or `ff_units=px` | Feedforward in rad/s or px/s instead of deg/s | `tracker.ff_units` |
| `ff_scale=K` | Feedforward times K | `tracker.ff_scale` |
| `ff_sign=-1` | Feedforward sign flipped | `tracker.ff_sign` |
| `ff_camera_rotation=K` | K times the camera's apparent rotation left in the feedforward | `tracker.ff_camera_rotation` |
| `switch_target_at_s=T,ID` | Follows target ID from simulation time T | `tracker.target_switch` |

Scale, lag and feedforward-rotation faults are only measurable while the true
bearing moves: re-acquire now and then (OP1 CENTER, then MODE TRACKER), as
`tools/validation/validate_tracking_debugger.py` does. The full workflow is in
[Debug a tracking run against truth](../../docs/how-to/debug-tracking.md).

## Outputs

- `oracle_run.json`: arguments, faults, the target, counters (frames, measurements,
  sent, clears, drops, frames without truth) and why it stopped.
- `oracle_measurements.csv`: per frame, the true bearing and rate it computed and
  what it reported.
