# Validation

Use an eligible Webots build from [runtime setup](../getting-started/runtime-compatibility.md), fast mode,
project-owned pacing and the complete scene/sensor load. Simulation timestamps
and sequence numbers determine cadence; monotonic wall time measures pacing.
The reference platform is Ubuntu 24.04 x86-64 with Python 3.12 and SUMO 1.18.0.
The build, automated and short integration checks run identically on Windows
10/11 x64. The kernel-timestamped arrival gates use Linux `SO_TIMESTAMPNS`, so
timing acceptance is certified on Ubuntu only; Windows runs are non-certifying.

## Build and automated checks

From the source root after [installation](../getting-started/installation.md):

```shell
python scripts/configure.py --check
python scripts/build.py
python scripts/preflight.py check
python -m unittest discover -s tests -v
```

The build command runs both native suites. Normal Python checks cover source/doc
links, acquisition, safety, measurement/offset control, operators, queues/emitter,
codecs, traffic, templates and the Git-free/local-world validation boundary.
They work from a clone or an unpacked archive with no `git init`. Optional tracker
OpenCV/UI tests explicitly skip without its extra; install it to validate the app.
Normal checks do not enumerate distribution inputs or reject a new local world
for being absent from the distributor allowlist.

Distributor checks are separate and never silently skip unreviewed source:

```shell
python -m unittest discover -s tools/release/tests -v
python tools/release/package_release.py --check
```

The first uses disposable Git fixtures to test strict export policy. The second
reviews the actual checkout's tracked/non-ignored source and requires its own
Git root; an archive needs no Git for ordinary work. A new local world should
pass normal validation and still fail export until reviewed. Do not widen the
built-in world list or ignore the failure to ship it. See [source packaging](source-packaging.md).

## Short integration runs

Follow [record and check a run](../how-to/validate-and-record-a-run.md) for a complete
receiver/metadata/telemetry plus local truth recipe, artifact meanings and failure
interpretation. [Command reference](../reference/commands.md) lists options and exit
semantics. The bare launches below exercise the rig; they do not themselves
prove complete network reception.

Use a new output name for each attempt:

```shell
python scripts/run_example.py single_drone --headless --quit --duration 8 --output outputs/check_single
python scripts/run_example.py multi_drone --headless --quit --duration 8 --output outputs/check_multi
python scripts/run_example.py moving_cars --headless --quit --duration 8 --output outputs/check_city
```

Each eight-second baseline run must produce and deliver 200 frames per camera,
1,000 samples per IMU/joint/gimbal stream, and 200 LRF samples. Check
`operator/queue_stats.csv`, `operator/network_summary.txt`, `scene_summary.txt`
and `webots.log`: no drops, consumer/sender errors, invalidations or warnings;
emitter active and clean shutdown. Short runs do not replace long acceptance.

Start a receiver in another terminal before launching an example to check
observed timestamps, sequences and local packet spacing. `--kernel-timestamps`
and `--arrival-score-json` are Linux-only; on Windows omit both, and the monitor
records non-certifying user-space arrival times:

```shell
python scripts/eo_net_monitor.py --duration 35 --quiet --kernel-timestamps --expected-sim-duration 8 --arrival-score-json outputs/check_receivers/arrival_score.json --csv outputs/check_receivers/summary.csv --samples-csv outputs/check_receivers/samples.csv
```

Require exact 25/125 Hz embedded cadence, consecutive sequences and no malformed
datagrams. For complete video, use three independent native receivers with the
generated per-camera SDP files, for example (the receiver is
`rtp4175_receiver.exe` on Windows):

```shell
build/udp_rtp/rtp4175_receiver --sdp-in outputs/check_single/operator/cam1.sdp --socket-buffer 8388608 --count 200 --duration 35
```

Use the corresponding Camera 2/3 SDP files in separate receivers and start all
three before a new eight-second example. The existing SDP files supply format
and endpoints; the new run supplies frames. Require 200 reconstructed frames
per camera and zero lost, incomplete, malformed, duplicate, reordered or expired
packets. Receiver idle timeouts before/after streaming are not packet loss.

## Control regression

Run the probe first, then the simulator in another terminal. The probe owns
gimbal telemetry port 5714 and Camera 1 metadata port 5601, so do not run the
general monitor, a tracker or the operator station concurrently:

```shell
python tools/validation/probe_moving_cars_control.py outputs/control_check/probe --timeout 50
python scripts/run_example.py moving_cars --headless --quit --duration 20 --output outputs/control_check/run
```

After both exit:

```shell
python tools/validation/score_moving_cars_control.py outputs/control_check/run outputs/control_check/probe
```

The probe sends EOM2 measurements of a constant off-centre synthetic pixel
against live Camera 1 metadata; trackers never command motor rates. Require
automatic Tracker authority from the first valid measurement, pan motion from
the tower PID, measurement expiry then timeout decay to zero after silence,
finite-rate FOV slew from one EOT1 FOV request, refusal of exactly one
unsupported-bearing measurement with every other tracker packet applied, OP1
all-stop to Manual and clean shutdown.
Do not stop another operator process to obtain a pass; use free ports and
preserve unrelated processes.

## Capacity and paced gates

Measure sustained unpaced capacity separately:

```shell
python scripts/run_example.py moving_cars --unpaced --headless --quit --duration 240 --output outputs/capacity_check
```

Require RTF ≥1.0 and verify the output emitter is bypassed. Traffic must reach
its configured sustained load; a brief startup run can overestimate capacity.

The scored paced gates certify timing on Ubuntu only, because they need kernel
receive timestamps. For a scored 120-second paced run, start the
kernel-timestamped receiver first:

```shell
python scripts/eo_net_monitor.py --duration 135 --quiet --kernel-timestamps --expected-sim-duration 120 --arrival-score-json outputs/paced_check/arrival_score.json --csv outputs/paced_check/monitor_summary.csv
```

In another terminal:

```shell
python scripts/run_example.py moving_cars --headless --quit --duration 120 --output outputs/paced_check/run
```

After both exit, score the combined evidence:

```shell
python tools/validation/score_moving_cars_pacing.py outputs/paced_check/run
```

Repeat with fresh output directories and durations 600/1800 seconds, receiver
durations 615/1815, and matching expected simulation durations. Use the numeric
limits in `config/simulation.yaml`; never lower fidelity or relax limits to pass.
The scorer requires exact counts, zero losses/errors, active emitter counters,
and a passing kernel-arrival score. Inhibit desktop idle/suspend and blanking
for scored long runs and restore prior settings afterward.

## Recorded local evidence

On Webots R2025a commit `177f893596c338bec88095ecf6c513e3847b19f1` (before the
R2027a switch; on R2027a, 60-second paced runs stayed within this pacing and the
240-second capacity was RTF 1.517, but the long gates were not repeated),
the complete ten-car/six-pedestrian city scene passed these baseline gates:

| Duration | RTF | Max lateness | Step p99 jitter | Minimum 125 Hz kernel arrival | Misses / invalidations / emitter drops | Stacked pairs |
|---|---:|---:|---:|---:|---:|---:|
| 120 s | 0.999853 | 24.241 ms | 15.355 ms | 7.015 ms | 0 / 0 / 0 | 0 |
| 10 min | 0.999975 | 31.048 ms | 14.983 ms | 7.017 ms | 0 / 0 / 0 | 0 |
| 30 min | 0.999993 | 31.027 ms | 15.290 ms | 7.018 ms | 0 / 0 / 0 | 0 |

The 30-minute run delivered 45,000 frames per camera and 225,000 samples per
125 Hz stream with no queue errors or gaps in kernel-stamped telemetry. The
240-second capacity result was RTF 1.489079. Separate native receivers rebuilt
500 complete frames per camera with zero packet loss, and live control passed.
These are local workstation/loopback results, not product certification.

The latest eight-second regression on all three examples again produced exact
counts with no drops/errors/invalidations. Independent city receivers rebuilt
200 complete frames per camera; every non-video sample retained exact 40 ms
or 8 ms simulation cadence and consecutive sequences. Existing example geometry,
camera views, controls and animation have also been checked visually in Webots.
Repeat those visual checks after geometry changes; documentation or packaging
edits alone do not require another inspection.

Raw captures, failed trials and implementation journals remain in the local
development archive, outside the distributed source. Known limitations are summarized in [known limits](../reference/known-limits.md).

## Clean checkout and source release

Validate a fresh local clone of the packaged source with the documented
environment, installation, configure, build and test commands. Build from empty
directories and run all examples. Check real packets/control, ignored outputs,
and a clean tracked tree afterward. Do not rely on a development environment,
copied build artifacts or user-defined environment variables. This checks source
reproducibility on the recorded actual simulator. Setup accepts the configured
Webots release; timing measurements remain specific to each tested build.

The [source packaging](source-packaging.md) workflow creates a separate review artifact;
it is not a prerequisite for normal source validation.
Before publication review the tree, features, omissions, license, codec coverage,
example results, limitations, clean-checkout report and exact remote operation.

## Release review

The [release checklist](release-validation.md) explains which earlier
results still apply, what to record about versions and how to check the public
guides on a separate graphics-capable machine. Clone/archive tests on the same
host establish source reproducibility. If the separate walkthrough is unavailable,
mark it UNVERIFIED and leave release readiness open.
