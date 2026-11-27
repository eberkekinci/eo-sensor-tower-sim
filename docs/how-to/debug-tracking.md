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
`outputs/debug_run_01/tracking_analysis/`, including `report.html`; the last line
prints its full path. Add `--no-html` to skip the report. Run it again with `--force` after
changing `config/tracking_analysis.json`. With several targets, `--target ID`
names the one the tracker should follow (ids are in `truth_targets.json`).

## 3. Read the findings

The first line is the verdict, for example:

```text
Most likely cause: the tracker used about 52 deg FOV while camera 1 was at 70 deg; the effective loop gain is x0.70.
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
| `controller.reset_storm` | The controller was reset often during steady tracking (operator mode changes and acquisitions are not counted) |

## 4. Read the report

Open `tracking_analysis/report.html` in a browser (double-click it; no network
or server is needed). It shows the same results as the summary, with a chart
behind each one. Read it top to bottom:

1. **The banner** answers "what is wrong?" in one sentence. Red with ✕ means a
   problem, yellow with ! only warnings, green with ✓ nothing found. The grey
   chips under it are the key numbers (camera FOV, the FOV your tracker used,
   bias, latency, how far off the target really was, phase margin).
2. **The findings** are the individual diagnoses, most important first.
   *Severity* says how much it matters, *confidence* how sure the analysis is.
   Open *Evidence* for the numbers behind the claim. *Show in chart* jumps to the
   chart that shows it; if the finding happened at a particular time, every
   time chart zooms there and the moment is shaded red.
3. **Skipped checks** say what this run could not measure and why. "Followed the
   target too closely" is normal for a good track: the bearing never moved
   enough to measure a scale or lag.
4. **The charts**, grouped by link of the loop. Start with *True error* under
   Outcome: it is how far the target really was from where the tower aimed, in
   pixels, while the tracker had control (the shaded band). Near zero is good;
   a constant offset is a bias; a regular wave is an oscillation. Then look at
   the chart a finding points to. In each tracker chart, compare what your
   tracker *reported* with the *true* value from the simulator: they should lie
   on top of each other, or on the dashed identity line in the geometry charts.

To look closer, drag or scroll in any time chart (or use the bar at the bottom
of the page); all time charts follow, and *Reset zoom* shows the whole run
again. Click legend entries to hide lines. The button at the top switches light
and dark. Every chart is described in the
[report reference](../reference/tracking-debug.md#report).

For the real-run smoke below, the report shows a red banner for the bias
(about −20 px on x), the true error sitting about 20 px off on x, and geometry
charts whose fit line runs parallel to the identity line, offset by the bias.

## 5. Swap test: your tracker or the tower?

When the findings leave you unsure which side is at fault, run the same scenario
again with the [oracle tracker](../../example_apps/oracle_tracker/README.md),
a debug tracker that reports exactly where the target is. If the problem stays,
it is on the tower side; if it goes away, it is in your tracker. The oracle
reaches the tower only as a tracker does, so nothing else changes.

1. Record your run (A) as in step 1:

   ```shell
   python scripts/run_example.py single_drone --debug-tracking --headless --quit --duration 50 --output outputs/swap_mine
   ```

   and run your tracker against it.

2. Record the oracle run (B). `--truth-stream` sends simulator truth on a debug
   port (5716); only the oracle reads it, never the tower:

   ```shell
   python scripts/run_example.py single_drone --truth-stream --headless --quit --duration 50 --output outputs/swap_oracle
   ```

   When it has started, in another terminal, on the camera your tracker used:

   ```shell
   python scripts/run_oracle_tracker.py --camera 1 --seconds 40 --output outputs/swap_oracle/oracle
   ```

   Repeat what you did in A (operator slews, re-acquisitions) so the runs are
   comparable.

3. Compare (after both simulators have exited):

   ```shell
   python scripts/analyze_tracking.py outputs/swap_mine --compare outputs/swap_oracle
   ```

   The comparison section names the side, for example
   `Oscillation 1.6 Hz in A, none in B (oracle): tracker-side cause.` and lists
   true error, oscillation, the FOV each tracker used, latency, saturation and
   both verdicts side by side. Writing the oracle's output to `RUN/oracle` is what
   marks B as the oracle.

4. Reproduce the suspected fault: record a third run with the oracle and that
   fault, for example the FOV the analysis implied:

   ```shell
   python scripts/run_example.py single_drone --truth-stream --headless --quit --duration 50 --output outputs/swap_fault
   python scripts/run_oracle_tracker.py --camera 1 --seconds 40 --fault fov_deg=52 --output outputs/swap_fault/oracle
   python scripts/analyze_tracking.py outputs/swap_fault
   ```

   Its verdict should name the same finding as A. Every fault and its expected
   finding is in the [oracle reference](../reference/tracking-debug.md#oracle-tracker).

The same comparison checks a controller: record two runs that differ only in
`--track-controller` (and its settings) and compare them; the section then
reports a controller swap. To confirm the analysis itself on this machine, run the
[validation matrix](../reference/tracking-debug.md#validation-matrix):

```shell
python tools/validation/validate_tracking_debugger.py --output outputs/tracking_matrix_01
```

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
