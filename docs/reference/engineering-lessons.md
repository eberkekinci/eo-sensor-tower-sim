# Engineering lessons

These notes explain decisions that are easy to undo accidentally. The examples
come from development measurements on the original workstation and historical
Webots builds. Their numbers describe those runs; they are not acceptance
results for a different build, machine or scene. Current behavior and policy are
specified in [requirements](requirements.md), [runtime compatibility](../getting-started/runtime-compatibility.md)
and [paced output](../concepts/time-and-paced-output.md).

## Rendering, clocks and delivery

Camera rendering happens inside `robot.step()`. In an early three-camera run,
a rendering step took 8.09 ms and ordinary steps about 0.29 ms. Even with precise
step release, observations after the call arrived unevenly. The useful relation
was approximately:

```text
arrival_interval[k] = nominal_step + step_duration[k] - step_duration[k-1]
```

The change in duration explains the bunching. Moving image copy, CRC and
conversion to workers reduced camera-step controller work by 11.8 times, but
left this rendering effect in place. Keep the worker separation for capacity
and isolation; do not treat it as an arrival-spacing repair.

The current paced path adds a bounded emitter hand-off, one simulation step of
latency, and independent sender workers. At the default 8 ms step, the batch
floor is 6 ms and the final sender floor is 7 ms. Both stages are active in the
supported paced baseline. Embedded simulation timestamps and sequences still
own cadence, matching and freshness. Linux kernel receive timestamps provide
separate arrival evidence; timestamps taken after a delayed application thread
wakes can bunch even when kernel arrivals were spaced correctly.

Historical experiments worth retaining:

| Experiment | Observation | Consequence |
|---|---|---|
| Native Webots realtime mode | Failed the measured pacing requirements on the tested original builds | Use fast mode with the project pacer. A capacity pass does not prove wall synchronization. |
| Host scheduler/CPU tuning and pacer catch-up throttling | Did not resolve the measured arrival problem | Do not repeat them without new evidence about the mechanism. |
| Staggering the cameras | 2.051% stacked arrivals against a 1% target; render work increased 58% | Rejected; it also breaks required camera simultaneity. |
| Disabling shadows and anti-aliasing | Render cost fell from 7.58 to 5.43 ms; stacked arrivals remained 20% | It changed rendering cost, but did not repair spacing. |
| A Python worker busy-waiting for 4 ms | Loop work p99 rose to 4.05 ms; a sleeping worker gave 0.90 ms | A thread can still stall the loop through the GIL. Heavy workers must release it. |

Deadlines must come from one immutable monotonic epoch. Chained relative sleeps
accumulate overshoot. Large interruptions invalidate a scored run; they do not
justify a catch-up burst or relaxed acceptance limits. After an interruption the
already-invalidated run may re-anchor its epoch at the late release and continue
(bounded by a recovery allowance), so clients keep receiving data; the epoch is
immutable for every run that can still pass. See [validation](../contributing/validation.md)
for the separate capacity and 120/600/1800-second paced gates.

## Geometry needs a real view

Webots Camera and Viewpoint use local **+X forward, +Z up**. Applying an OpenGL
−Z-forward convention once produced a mathematically perfect look-at residual
and a visibly wrong view: the horizon was rolled 79.3 degrees and the ground
was outside the frame. A numeric residual only checks the model used to compute
it. Use `scripts/compute_viewpoint.py` for the main view and inspect actual sensor
views when changing mounts. [Frames and units](frames-and-units.md) records the
approved signs and parent chain.

The reusable tower has a `Pose` root under the vehicle's `extensionSlot`.
An earlier nested root `Solid` without `Physics` left the dynamic sensor head
fixed in the world while the mast followed the vehicle. Preserve the physical
parent relationship. A new assembly or transform needs a GUI drive/axis check
with a predicted observation, alongside the numerical checks.

## Measure each proposed optimization

An earlier diagnostic sink ignored its configured capacity and terminal-echo
setting. Making it honor those settings, with echo off by default, reduced
non-camera controller work p50 by 13.8% and terminal output by 99% in the recorded
comparison while retaining structured diagnostics. No camera-render speedup
was established. Keep diagnostics bounded and use their existing configuration.

Reducing the camera far plane from 2000 m to 100 m passed short control checks
but worsened median camera-step wall interval from 13.681 to 16.079 ms. That
change was rejected. A plausible rendering optimization still needs measurement
and a visual check before retention.

Queues in those baseline runs reached depths of only one or two, with no drops.
Increasing their capacity would have added stale-data tolerance rather than
fixing a demonstrated bottleneck. Investigate the consumer and release path
before increasing a queue. Preserve failed runs as well as successful ones.

## Small visual changes can hide rate errors

The first continuous-zoom restoration advanced its actuator in two hooks per
step. It looked smooth but moved from 70 to 60 degrees in 0.496 s, about twice
the required 10 degrees/s. One advance per step restored a 1.000-second sweep.
Check actual intermediate FOV and elapsed simulation time, not just endpoints.
Frame sidecar FOV is read by the sender after video send and can be newer than
capture during slew; it is not a calibrated acquisition-time snapshot.

Camera anti-aliasing reduced visible edge crawling in the simulator camera
views. Tracker-window tearing is a separate display issue. Neither observation
establishes an arrival-spacing repair. Propeller motion is graphics animation,
not a physical rotor model.

## Assets, sampling and claims

A missing stock `Floor` PROTO once removed the ground and its collision surface,
so the vehicle fell. Webots could still start. Check declared dependencies before
launch and inspect controller logs and completed streams afterward. The
[asset check](../how-to/check-world-assets.md) covers declared PROTO availability;
it does not certify every nested texture or mesh.

Interpolating 8 ms IMU samples does not create physical information between
samples. Do not claim substep sensing, calibrated real-world gimbal fidelity,
or ground-truth tracking-error scores from this test rig. The latter reporting
remains deferred. The 50 fps profile remains EXPERIMENTAL after its failed
30-minute pacing gate.

## Historical evidence

The migration keeps original reports, scripts, configurations, frozen/failed
results and Git history in an ignored local archive under
`.local/legacy_reference/`, with an inventory and verified hashes. Those reports
use old paths and contain superseded decisions, including an exact simulator
pin and an opt-in emitter. Consult them for evidence, then apply current
requirements. They are not bundled into source exports or pushed to GitHub.
