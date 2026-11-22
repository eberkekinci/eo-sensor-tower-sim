# Debug a tracking run against truth

Use this when the tower does not follow a target the way you expect and you want
to know which link is at fault: your tracker (FOV, camera model, timestamps,
feedforward, noise, wrong target), the simulator's sensors, the track controller,
the motors, or the loop as a whole. You record a run with truth, then analyse it
offline. Nothing here changes the control path.

Finish [installation](../getting-started/installation.md) first. Use your own
simulator: close nothing you did not start, and make sure no other simulator or
client holds the [endpoints](../reference/protocols.md#endpoints-and-clocks).

## 1. Record

Start the simulator with `--debug-tracking` and a new output directory:

```shell
python scripts/run_example.py single_drone --debug-tracking --headless --quit --duration 75 --output outputs/debug_run_01
```

Then run your tracker against it as usual (or the
[operator station](../../example_apps/operator_station/README.md)). The tower
prints `[operator] tracking debug recording: <dir>` at startup. To try another
track controller for this run only, add
`--track-controller module:Class --track-controller-settings path.json`
([controller choice](../reference/track-controller.md#selecting-a-controller)).

The analysis needs the tracker to follow the target with the tower in TRACKER,
and the scale and lag checks need the true bearing to move: include an operator
slew or a re-acquisition if you want those measured.

## 2. Analyse

After the simulator has exited:

```shell
python scripts/analyze_tracking.py outputs/debug_run_01
```

It refuses incomplete recordings with the reason (dropped rows, a run still
going, truncated files, incomplete truth). It prints a summary and writes
`outputs/debug_run_01/tracking_analysis/`. Run it again with `--force` after
changing `config/tracking_analysis.json`. With several targets, `--target ID`
names the one the tracker should follow (ids are in `truth_targets.json`).

## 3. Read the findings

The first line is the verdict, for example:

```text
Most likely cause: the tracker used about 52 deg FOV while camera 1 was at 70 deg; the effective loop gain is x0.76.
```

Then the key metrics, the findings (each with severity and confidence, most
important first) and the skipped checks with their reasons. `findings.json` holds
each finding's evidence (numbers with units and intervals);
`signals.csv` and `measurements.csv` hold the joined time series for your own
plots. Every check, formula and finding id is in the
[analysis reference](../reference/tracking-debug.md#analysis).

| You see | It means |
|---|---|
| `tracker.wrong_target` "pointed at no truth target" | Your tracker followed something that is not a truth target (often scenery: a box acquired without the target in it) |
| `tracker.fov_scale`, `tracker.axis_scale_mismatch` | Your pixel-to-angle conversion uses the wrong FOV, or the wrong image dimension on one axis |
| `tracker.bias` | Your reported point sits a constant offset from the target's centre (principal point, or where on the target your box sits) |
| `tracker.capture_time_mismatch`, `tracker.fov_claim_mismatch` | Your measurement's capture time or FOV is not the frame's |
| `simulator.metadata_fov_stale` | You used the FOV the metadata gave; it was newer than the frame during a zoom (not your fault) |
| `tracker.ff_*` | Your feedforward has the wrong units, scale, sign, lag, or still contains the camera's rotation |
| `controller.*` | The track controller pushes the wrong way, fails, is slow, saturates, or compensates latency badly |
| `motors.*`, `simulator.*` | The plant or the tower's own sensors |
| `loop.*` | The predicted stability from `loop_model()`: low margin from the controller and plant, or from your tracker's scale |
| Skipped scale or lag "followed the target too closely" | Not measurable in this run; add a slew or a re-acquisition |

## Real-run smoke

To check the whole chain on a real run (tower, station tracker and analysis):

```shell
python tools/validation/run_tracking_smoke.py --output outputs/tracking_smoke_01
```

It launches its own `single_drone` simulator, aims camera 3 at the drone's turn
point with OP1 nudges, gives the tower tracker authority and starts the headless
operator station on camera 3 just before the drone dwells there, then analyses
the run. (A plain headless station acquires its centred box at startup; in
`single_drone` the drone is 17 deg above camera 1's centre and about 9 px wide,
so it would track scenery.) Expect the station's LRF near 26 m, latency of tens
of milliseconds, no controller, motor, simulator or loop finding, and a
`tracker.bias` of about 20 px on camera 3: the CSRT box sits off the drone's box
centre. Scale and lag are skipped because the tower follows the drone closely.
