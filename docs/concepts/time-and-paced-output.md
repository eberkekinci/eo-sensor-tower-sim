# Paced output

Webots fast mode supplies capacity; the project Supervisor schedules simulation
steps against `monotonic_ns()` deadlines from one immutable epoch. Sensor
timestamps always remain simulation time. Ordinary lateness shortens the next
wait; a configured large interruption (default 250 ms late, for example a desktop
stall while dragging a window) invalidates the run permanently.

An invalidated run is never timing evidence, but it does not have to stop. The
scene pacer and the output emitter each re-anchor their schedule at the late
release and continue: skipped wall time is never paid back, so there is no
catch-up burst, and the emitter discards any stale backlog and resumes with the
newest batch. Video and telemetry therefore keep flowing to clients. More than
`interruption_recovery_limit` interruptions within `interruption_recovery_window_s`
(default 5 within 60 s, in `config/simulation.yaml` and `config/pipeline.yaml`)
ends recovery: a validation run stops, an interactive scene continues unpaced
and the emitter stops releasing. `scene_summary.txt` and `network_summary.txt`
keep `invalidated` set and count the recoveries; the scorers refuse such runs.

Camera rendering occurs inside `robot.step()` and makes camera steps longer
than intervening steps. Releasing data directly after that call can bunch packet
arrivals even when overall simulation time follows wall time. Moving image copy
or conversion to a worker alone does not remove that discontinuity.

## Delivery path

Each simulation step submits one complete sensor/state batch through a bounded,
nonblocking emitter hand-off. The emitter releases batches on an absolute wall
grid with one step of latency and a configured minimum release interval.
Independent network workers apply a per-stream sender floor after the previous
send completes. The simulation loop never waits for either stage or performs
network I/O.

At the supported 8 ms step:

| Setting | Value |
|---|---:|
| Emitter latency | 1 step |
| Batch release floor | 6 ms |
| Sender floor | 7 ms (`sender_spacing_fraction: 0.875`) |
| Large interruption threshold | 250 ms |

`config/pipeline.yaml` owns the emitter settings. The experimental 4 ms profile
uses its own 3 ms batch floor and 3.5 ms sender floor; it has not passed the
required long-run timing tests. `--unpaced` bypasses both stages for capacity measurement.

## Use the right clock

Each stream has its own sequence; cameras/metadata carry capture simulation time,
EOM2 preserves that time, and EOT1 FOV requests are stamped with simulation reception time.
Their exact rules and restart/wrap behavior live in [protocols](../reference/protocols.md).
A matched sidecar's FOV is read on the sender worker and can be newer than capture
during slew/backlog; it is not a frozen capture-time optics snapshot. Local truth
is also not an independently calibrated camera-latency or tracking-error score.
[Record/check a run](../how-to/validate-and-record-a-run.md) distinguishes these files
from wall pacing evidence. Compare host-monotonic values only within their clock
domain; a simulation timestamp minus wall time is not an end-to-end latency.

## Arrival evidence

`pipeline.emitter.enabled: true` is active on paced example runs and
`simulation.realtime_pacing.arrival_spacing.enforced: true` makes the supported
spacing check mandatory. The scored run requires live emitter counters and a
passing arrival score for every delivered EOT1 stream. Linux `SO_TIMESTAMPNS`
captures kernel UDP receive timestamps for this diagnostic gate, so it is scored
on Ubuntu only; Windows has no kernel receive timestamps and its runs are
non-certifying.

Application receive-loop timestamps can bunch when a receiver wakes late even
if packets reached the kernel separately. Kernel timestamps describe local
network arrival; embedded simulation timestamps and sequences still determine
sample cadence, identity and freshness. Local loopback results do not guarantee
spacing across another network or receiver.

The validated full city scene passed the 120 s / 10 min / 30 min gates on the
selected nightly, with zero missed deadlines, invalidations, emitter drops or
stacked pairs. The 30-minute minimum 125 Hz kernel arrival interval was 7.018 ms.
See [validation](../contributing/validation.md) for measurements and runnable reproduction.
