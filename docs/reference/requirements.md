# Requirements

## Runtime and scope

Use official Webots R2025a builds in fast mode with project-owned absolute-deadline
wall pacing. The runtime compatibility floor is commit
`177f893596c338bec88095ecf6c513e3847b19f1`, inclusive: any build containing
that commit or descending from it is eligible. This minimum-commit policy
replaces the earlier exact build pin. It accepts official nightlies or releases
within R2025a; a later date or a larger-looking hash alone does not prove ancestry.

`config/simulation.yaml` owns the minimum, upstream repository and separately
recorded validated reference build. Setup verifies installed identity and commit
ancestry once, saving local compatibility evidence for offline launches. Run
metadata and console identity report the actual installed build. A compatible
later build is expected to work; published timing measurements remain tied to
the recorded tested build and must not be presented as measurements of another
binary. Repeat affected local validation after changing installations. See
[runtime setup](../getting-started/runtime-compatibility.md).

The product is a test rig for external trackers. Developing or improving
appearance-tracking algorithms, autonomous target selection, camera handover,
production-gimbal fidelity and realistic aircraft/autonomous-driving control
are outside scope. The city example uses the existing stock Webots/SUMO traffic
fixture.

### Platforms

Ubuntu 24.04 x86-64 and Windows 10/11 x64 are supported from one codebase with
the same commands. Every project script is Python and must run on both systems;
platform differences live in `eo_runtime.host`, and shell, batch or PowerShell
twins are not added. Each system builds and loads its own native bridge format.
Ubuntu is the timing reference: the kernel UDP arrival-spacing gate needs Linux
receive timestamps, so timing acceptance is certified on Ubuntu only and Windows
timing evidence is non-certifying. Windows pacing processes use the
high-resolution performance counter and request 1 ms timer resolution. Windows
build and tests run in CI; its Webots runtime paths remain unverified until a
Webots CI job or a Windows workstation confirms them.

### Example applications

The manual console and optional OpenCV tracker live in example_apps/manual_control/
and example_apps/tracker/; the operator station in
example_apps/operator_station/ combines them without changing the tracker. Both are external clients that demonstrate the public
interfaces and can be replaced with your own applications. OpenCV is optional;
the base simulator and manual console do not require it. The tracker's appearance
algorithm and UI behavior are preserved, as is the manual-console command.
Packaging and integration do not extend the project into tracker development.

The eo_tracking package provides shared measurement and tower-control code.
Its documentation must cover the module APIs, image/frame signs and units,
timestamps and sequences, PID, feedforward, gyro compensation, offsets,
configuration, authority, safety and diagnostics. Each example needs setup,
operation, safe shutdown, extension guidance and runnable validation that can
be followed from public documentation. Record automated results and visual
checks separately.

## Sensors and timing

| Stream | Supported default |
|---|---|
| Physics | 8 ms step |
| Camera 1 (`cam1`) | 640 × 512 color, 25 fps, 60° / 70° / 80° presets |
| Camera 2 (`cam2`) | 640 × 512 application grayscale, 25 fps, 30° / 40° / 50° presets |
| Camera 3 (`cam3`) | 640 × 512 application grayscale, 25 fps, 6° / 8° / 10° presets; envelope 5°–10° |
| Payload and vehicle full IMUs | Separate frames/devices, 8 ms / 125 Hz each |
| Pan/tilt feedback and gimbal state | 8 ms / 125 Hz |
| Scalar LRF | 40 ms / 25 Hz |
| Sensor geometry (frame tree) | static; first step, then every 1 s |

The camera rows are the shipped camera catalog on the default single tower
([towers and cameras](#towers-and-cameras)). All present cameras stream
simultaneously without handover. Cameras with commandable FOV (all three by
default) slew internally at 10°/s; metadata publishes actual intermediate
horizontal FOV. A camera configured without commandable FOV stays fixed during
a run. Camera anti-aliasing and graphics-only propeller animation
are enabled in the examples.

`baseline_25fps` is the default. The opt-in `camera_50fps` profile uses 4 ms
physics, 20 ms cameras, 8 ms IMU/joint sampling and 40 ms LRF sampling. It remains
**EXPERIMENTAL** because its required 30-minute pacing gate failed. Timing,
physics, FOV, transform, queue and scene changes invalidate affected evidence.

## Towers and cameras

The vehicle carries a layout of towers declared in `config/towers.yaml`. A
**tower type** defines everything a tower is: structure, bodies and masses,
joints, motors, damping, limits, command safety, center policy and the head
sensors every tower has (payload IMU, LRF, pan and tilt position sensors). A
**tower** names its type, its mount on the vehicle, the cameras it carries, its
port block and optional overrides of its type's values. Every tower is complete
and independent: its own devices, command validation and safety layer, operator
authority and track controller, tracking its own target. The vehicle IMU belongs
to the vehicle; a layout has one.

Cameras form a catalog in `config/sensors.yaml`: `cam1`, `cam2` and `cam3`. Each
has a fixed camera ID (1–3), RTP SSRC and video and metadata ports, which do not
depend on the tower that carries it, plus its color output, resolution, rate,
FOV presets or fixed FOV, and its mount on the sensor head. A tower carries one
to three catalog cameras and a camera sits on at most one tower. A catalog
camera on no tower is not rendered, has no stream, and commands naming its ID
are refused. A layout has at most three cameras: the default profile is
validated with three 640 × 512 renders and the wire carries camera IDs 1–3.
Any camera may have commandable FOV: gimbal state reports the active FOV of
cameras 1, 2 and 3 in fixed fields (EOT1 version 2); a field whose camera is
absent reports NaN.

Port block 0 keeps the shipped ports and unprefixed device and frame names
(`pan_motor`, `sensor_head`, `cam1`). The default layout is one tower,
`tower_a`, of type `standard`, carrying all three cameras; it is the reference
for every published timing result. A layout carries one to three towers (each
carries at least one camera), each mounted on the vehicle or on an earlier
tower: on its base (fixed to the vehicle, so the lower tower's pan and tilt
never move it) or on its sensor head (riding the lower pan and tilt; the upper
joints move only on command and nothing undoes the lower motion); the first uses port
block 0, and a tower in block k prefixes its device and frame names with
`<tower>/` and shifts its own ports by k × 1000. Only the first tower's operator
drives the wheels. Preflight refuses towers whose swept volumes can meet each
other or the vehicle (a base may stand in the deck but must rise above it),
cameras that look across the vehicle or another tower at home, and a riding
tower that can hit its parent over the parent's tilt range; a tower on another's
base gets a launcher-drawn bracket that the check includes. Brackets and
spacers are aluminium Solids with collision boxes whose mass joins the body
that carries them.

## Frames and motion

World axes are ENU; vehicle axes are forward/left/up. Camera local +X is forward
and +Z is up. Pan about +Z is positive left; tilt about +Y is positive down.
Pan zero is vehicle forward and tilt zero is horizontal. The parent order is
vehicle → tower base → pan → tilt → sensor head. Payload sensors follow both
joints; the vehicle IMU remains rigid to the vehicle. config/towers.yaml and
config/sensors.yaml own the tower structure and its physical parameters: the
launcher writes them into each tower of the run's world, the scene Supervisor
refuses a world that differs, and the simulator publishes the frame tree on
sensor_geometry so clients never hard-code mounts or camera placement. Device
and frame names follow `src/eo_acquisition/device_table.py` and
[frame definitions](frames-and-units.md); names in port block 0 are fixed.

Operator pan is continuous and telemetry is unwrapped. Tilt remains ±60°.
Center takes the shortest route to an equivalent vehicle-forward heading.
Rate commands act through joints, motors and physics; never teleport joint
positions to implement velocity commands. Preserve configured torque, damping,
mass, inertia, limits and acceleration/rate shaping.

## Commands and safety

Startup commands zero rate until valid input arrives. Refuse malformed,
out-of-range, stale or replayed commands. Input loss decays commanded rate to
zero; it must never retain a nonzero rate indefinitely. The controller stamps
rate-command reception in simulation time for freshness. EOM2 measurements keep
their source frame's simulation timestamp and sequence.

Preserve Manual/Tracker authority, explicit-stop barriers, independent source
sequences, bounded wheel pulses, PID/feedforward validation, persistent image
offsets, timeout/decay and limit protection. Trackers supply captured-frame
measurements (EOM2) and may request zoom (EOT1 FOV); they never command motor
rates. The tower closes the track loop itself: its track controller turns
measurements into rates, is replaceable by subclassing `TrackController`, and
the safety layer stays downstream of it. The optional example tracker remains a
separate client process; simulator authority and safety do not depend on it.

## Data pipeline and validation

Simulation time is authoritative for samples, commands, logs and Supervisor
truth. Consumers use embedded timestamps and sequences for cadence and loss.
Diagnostics are bounded. Camera queues use bounded drop-oldest behavior and
movement commands use latest-valid-command-wins semantics.

Paced output passes through one bounded emitter hand-off with one step of
latency, then independent sender workers. At the default step the batch floor
is 6 ms and the sender floor is 7 ms. Unpaced capacity measurement bypasses
both pacing stages. The simulation loop must not wait on conversion, logging,
encoding, networking or consumers; workers must release the GIL during heavy
work. See [paced output](../concepts/time-and-paced-output.md).

Measure sensor cadence from observed simulation timestamps and sequences.
Capacity must reach RTF ≥1.0 separately from scored paced fidelity. Acceptance
requires passing 120 s / 10 min / 30 min full-load pacing and kernel UDP
arrival-spacing checks against the configured limits. New spatial claims also
require a falsifiable prediction and human GUI confirmation. Local loopback
evidence does not certify another workstation, network or tracker.

## Source setup and validation

Normal source installation, preflight, building, tests and running must work from
both a clone and an unpacked source archive without initializing Git. Local
worlds/configuration do not become distribution inputs merely by passing normal
checks. Distributor validation is a separate explicit maintainer operation:
retain Git-based reviewed-source enumeration, the release allowlist, omission
rules and the three explicitly named built-in worlds. Export must fail on
unreviewed source, including an ordinary new world; never silently omit it.
Run preflight checks declared world/local-PROTO dependencies against local
files, the Webots cache or HTTP availability before creating run outputs. This
does not certify nested remote meshes/textures or scene completeness.
Preflight checks prerequisites for the selected operation before scene/app
startup and preserves unrelated process/port owners. One checkout-local editable
installation remains required; no manual environment exports are needed.

## Frame metadata and optics

The existing video sender preserves each source sample timestamp/sequence and
reads actual FOV from the shared active-FOV registry on its sender worker after
sending video. The FOV is an actual intermediate actuator value, not a requested
preset, but it is not an acquisition-time snapshot stored with the raw frame.
During slew or a backlog it can be newer than capture. Use the matched sidecar
value, allowing for this timing difference; it is not independently calibrated
capture-time optics. Ground-truth tracking-error reporting is offline:
`--debug-tracking` records truth, tracker packets, frame FOVs and per-step
controller data without affecting the control path, and
`scripts/analyze_tracking.py` checks each link of the loop against truth and
writes a self-contained HTML report ([debug tracking](../how-to/debug-tracking.md)).
The only live consumer of truth is the debug oracle tracker: `--truth-stream`
(off by default, never enabled by configuration alone) makes the scene
Supervisor send its truth rows on a separate debug port from a worker thread.
The tower never opens, receives or reads that stream; the oracle reaches the
tower only as a tracker does, with measurements through validation, authority
and the safety layer ([scene truth](protocols.md#scene-truth-debug-only)).
