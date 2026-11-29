# Record and check a run

Finish [installation](../getting-started/installation.md), including native build.
Use the source root and its `python` in both terminals. This recipe
records a small baseline integration check, with local truth and complete stream
verification. It does not certify pacing or tracking accuracy. Run one rig and
one receiver; close only clients you own that conflict with its
[video/telemetry endpoints](../reference/protocols.md#endpoints-and-clocks).

## Capture a finite baseline

Finish `python scripts/preflight.py run single_drone` before starting
the finite receiver, especially with a cold [asset cache](check-world-assets.md).
Choose unused paths for each attempt. Terminal 1, receiver first:

```shell
python examples/receive_streams.py --expected-sim-duration 8 --timeout 40 --output outputs/record_receive_01
```

Wait for READY. Terminal 2:

```shell
python scripts/run_example.py single_drone --truth --headless --quit --duration 8 --output outputs/record_rig_01
```

After **both** exit, Terminal 2:

```shell
python scripts/check_scenario_run.py single_drone outputs/record_rig_01 --write-json outputs/record_check_01.json
```

Require all three exits 0 and every `checks` value true in receiver summary.json
and record_check_01.json. Each camera must have 200 complete matched frames;
metadata/LRF each 200, payload IMU/vehicle IMU/joint/gimbal each 1,000. Require
exact embedded 40/8 ms cadence and consecutive per-stream sequences, correct
RTP time/identity, zero packet/frame/join losses or decoder errors. Producer
queue counts alone do not establish network delivery. Idle native receive
timeouts alone are not packet loss. A Webots exit 0 alone is also insufficient:
it can conceal a controller failure, so retain logs and completion checks.

The same recipe accepts multi_drone or moving_cars in **both** rig/checker
commands, with fresh output paths (city requires SUMO). The checker compares
current config to recorded truth; preserve that config before further edits.
It expects baseline_25fps and --truth; do not use it to certify the experimental
profile or unpaced capacity. See [create/edit a world](../tutorials/create-a-world.md)
to run the same check on my_example.

## What is recorded

| Location | Meaning / review |
|---|---|
| Rig run.json | Actual Webots command/commit/compatibility, profile/input selection/duration and traffic identity |
| Rig webots.log, scene_summary.txt | Controller startup/errors/warnings, requested final simulation duration and pacing invalidation/completion |
| Rig pacing.csv | Monotonic deadline/release evidence; analyze with approved gates, separately from embedded sample time |
| Rig ground_truth.csv | t=0 plus each step: analytic commanded target poses; Supervisor vehicle/head/city readbacks. [Truth limitations](../tutorials/create-a-world.md#truth-fields) |
| Rig operator/queue_stats.csv | Eight streams: published/consumed counts, depth 0 after shutdown, high-water ≤ capacity, no dropped_oldest/consumer_errors |
| Rig operator/network_summary.txt | Sender errors 0, active emitter, no emitter drops/invalidation, clean pipeline/emitter/command thread joins |
| Rig operator/tracking_debug/ (only with --debug-tracking) | Per-step controller inputs/outputs/diagnostics, tracker packets with outcomes, frame FOVs and run.json with recorder completeness; [tracking debug](../reference/tracking-debug.md) |
| Rig operator/operator_summary.json, diagnostics.csv, tracking_pid.json | Authority, accepted/ignored/refused/expired counters and bounded diagnostics/PID history when written; not a complete event archive |
| Receiver summary.json | Complete/matched frame and all telemetry counts, bounded join and native loss/error diagnostics |
| Receiver samples.csv | Every received non-video sample: stream, sequence, simulation ns, RTP ticks and decoded values |
| Receiver camera1/2/3.yuyv and JSON | **First** complete matched frame per camera (655,360 bytes each) and its sidecar; not an eight-second video recording |

The focused receiver verifies all frames but only saves the first image. For
continuous raw YUYV files, the existing [native receiver](../reference/commands.md#native-receiver-and-maintainer-entry-points)
offers --raw-out; it does not save matched metadata/indexes for you. Do not run it
on a port already owned by the focused receiver or tracker. Three raw baseline
streams total 49,152,000 bytes/s before telemetry; plan storage and measure the
recording consumer separately. Slow disk/network work belongs outside the
simulation loop and can cause consumer losses; do not hide them.

Save the exact scenario/common config, source commit **and working changes**
(or reviewed archive digest), runtime receipt, OS/graphics/host and relevant
dependency versions alongside local evidence. run.json does not contain a source
inventory or full config snapshot. In an archive, use its inventory/digest rather
than initializing Git. Inspect files before sharing; keep captures/local paths
and evidence out of distributed source.

## Interpret, stop and retry

For clean input expect no unexplained warnings/errors, no pacing invalidation,
bounded empty queues and clean shutdown. Control refusal demonstrations inject
specific malformed/unsafe packets on purpose: correlate their diagnostics with
the [measurement](../tutorials/measurement-control.md) demonstration
phase, rather than calling them unexplained corruption. Capture every failed
attempt separately. After a short interruption a run re-anchors its pacing and
keeps streaming (see [paced output](../concepts/time-and-paced-output.md)); it stays invalidated,
and a successful visual check does not turn that run into a timing pass.

Use **simulation** timestamp differences and sequences for cadence, matching and
measurement freshness. Kernel receive times measure local arrival; application
wakeups can bunch. [Paced output](../concepts/time-and-paced-output.md) explains delivery stages.
For kernel-arrival scoring use the separate monitor recipe in
[validation](../contributing/validation.md#capacity-and-paced-gates); it cannot share telemetry
ports with this receiver. Short smokes and GUI checks are not the scored
120/600/1800-second or sustained-capacity gates.

A completed --quit closes the owned rig, and the receiver exits after its counts.
For interruption, Space STOP/Q in an owned console if present, Ctrl+C in the
receiver, then Ctrl+C in the launcher; preserve partial outputs and use `_02`
paths for the retry. No config changes in this recipe need restoration.
[First-run recovery](../getting-started/first-run.md#locate-results-retry-and-clean-up)
and [troubleshooting](troubleshoot.md) cover missing files/data or port owners.
For ground-truth tracking error, record with `--debug-tracking` and analyse the run
([debug tracking](debug-tracking.md)).
