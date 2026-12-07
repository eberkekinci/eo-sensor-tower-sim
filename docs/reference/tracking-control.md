# Shared tracking control

`src/eo_tracking` converts **captured-frame measurements** to joint-rate demands.
It contains no appearance tracking, target selection, Supervisor-truth input or
camera handover. The optional external [OpenCV app](../../example_apps/tracker/README.md)
owns appearance processing. [EOM2 fields](protocols.md#eom2-captured-frame-measurements)
define the wire format. [Measurement flow](../concepts/measurement-control.md)
shows component ownership.

## 1. Module APIs and boundaries

| Module | API / responsibility |
|---|---|
| measurement | frozen `TrackingMeasurement(seq, frame_seq, sim_time_ns, camera_id, horizontal_fov_rad, tracking_valid, feedforward_valid, gyro_enabled, position_error_x, position_error_y, speed_feedforward_x, speed_feedforward_y, received_s=0)`; `encode(record)->bytes`, `decode(bytes)->record`; EOM2 schema/codec loader |
| producer | `MeasurementProducer(config,width=640,height=512)`; `measure(seq,meta,center,samples,gyro_enabled=True)->TrackingMeasurement`; `reset()` clears previous-frame history |
| motion | `GyroPoint(seq,sim_time_ns,angular_rate_rad_s)`; `ray_from_angles(x,y)`, `angles_from_ray(ray)`, `rotate(ray,rotation_vector)`, `camera_rotation(ray,samples,start_ns,end_ns,max_gap_s)`, `apparent_rates(ray,omega)`, `joint_jacobian(ray,tilt)`, `solve_rates(matrix,demand,minimum_determinant)` |
| controller | `TrackController` base class, `ControllerSetup`, `ControlInput`, `ResetEvent`, `ControllerStatus`, `CameraModel`; `load_track_controller(root,tracking,step_s=,cameras=,motor_max_rate_rad_s=)` imports and builds the class selected in config; see [track controller API](track-controller.md) |
| pid | default controller `TrackingPid(setup)`, a `TrackController`; `update(ControlInput)->(pan,tilt)`; `reset(event)`; `status()`, `diagnostics()`, `loop_model()`; validates its own settings (config/controllers/pid.json); all internal angles/rates in radians |
| example_controller | `ProportionalController`: teaching example of a custom controller, not tuned for production |
| source | `MeasurementProtocol(legacy,measurement_codec='eom2').decode(bytes)` routes EOT1 FOV or EOM2; `TrackingCommandSource.poll(now_s)` stamps local receive time while draining the bounded input queue |
| control | `TrackingOperatorControl(operator_config,safety,acquisition,control,tracking_config=...,controller=None)`; `step(now,positions,manual,tracker)->wheel_rates`; `status(now,positions)->dict`; integrates authority, validation, offsets and the track controller upstream of physical safety; refuses controller faults and bad output |
| config | frozen `TrackingConfig` (shared settings and the `controller` choice); `load_tracking_config(root)` reads exactly `config/tracking_control.json`, rejects missing/unknown/invalid keys; it does not read controller settings |

`meta` for `measure` supplies camera_id, sequence, sim_time_ns and
horizontal_fov_rad from the matched frame. `center=(u,v)` is the external
appearance/manual result in pixels; samples expose the three GyroPoint attributes
and are ordered by simulation time. It is legal to reuse this helper without
using the bundled tracker. Pure functions/producer/config need no Webots import.
Other-language clients can implement the [wire and projection](protocols.md)
directly. Controller/PID/control/source are composed by the rig, not required in a client.

`MeasurementCodec` supplies encode/decode; built-in `eom2` resolves to
`eo_tracking.measurement:Eom2Codec`. `load_measurement_codec(spec)` accepts an
installed no-argument `module:Class`. Local `received_s` is never transmitted.
See [codec API](codec-api.md).

## 2. Inputs, outputs, frames and sequence spaces

EOM2 is a target bearing and optional target angular motion. It is the only
way a tracker influences tower motion: trackers never command motor rates, and
the tracker port refuses EOT1 MOVE, CENTER and STOP (`wrong_profile`). This PID
turns measurements into rates inside the tower process, upstream of authority
and gimbal safety. Trackers may also send EOT1 FOV requests (zoom), which pass
the same authority.

For EOM2 copy `frame_seq`, capture `sim_time_ns`, camera and actual FOV from a
complete [RTP/metadata match](protocols.md#video-and-matched-frame-metadata).
Packet `seq` strictly increases for the single tracker writer, independent of
per-camera frame sequences, output sensor sequences, OP1 sequences and internal
safety sequences. Packet sequences should survive client restart within a run;
the shipped client seeds with host `monotonic_ns` for ordering only. This is not
the source clock. Across hosts coordinate ordering; do not assume their clocks
or sequence seeds agree. A new simulator session resets receiver history.

Camera +X is forward, -Y image right, -Z image down. Pixel u,v increase right/down;
pan + turns left; tilt + turns down. All three have parallel camera axes at their
distinct mounted origins. Use payload gyro, not vehicle gyro, for camera rotation.
[Frames](frames-and-units.md) gives devices, mounts and examples. EOM2 error is
degrees; EOM2 FF degrees/s; horizontal FOV radians; output motor rates rad/s.
No EOM2 field is a world position or a truth tracking-error measurement.

## 3. Pixel projection and actual FOV

For W=640,H=512 and square pixels, `f=W/(2*tan(FOV/2))`, `cx=W/2`, `cy=H/2`.
The producer computes `ax=atan((u-cx)/f)`, `ay=atan((v-cy)/f)` then sends degrees.
Both use the same focal length; do not substitute horizontal FOV for vertical
FOV. The optical model is centered and undistorted. `ray_from_angles(ax,ay)` is
`(1,-tan(ax),-tan(ay))`; inverse is `atan2(-y,x), atan2(-z,x)` and rejects x≤0.

Hand check at 70° FOV: center → zero bearing, right boundary → +35° x,
bottom boundary → about +29.26° y. At zero tilt near center, x>0 commands
negative pan and y>0 positive tilt. Away from center use the full projection
below. FOV comes from that frame's metadata, including finite-rate zoom.
The current sender reads active FOV at worker send time, not from a frozen
capture-time snapshot; during zoom it can be newer than capture. Preserve this
[metadata limitation](protocols.md#video-and-matched-frame-metadata).
The controller validates (0,π) and forward bearings but does not rejoin the
measurement against historical outbound metadata; the client must supply it
honestly. [Executable measurement example](../tutorials/measurement-control.md)
uses manually specified pixels with real metadata and labels that limitation.

## 4. Capture time, receive time and validity

Capture time is source-frame simulation time; `received_s` is the loop's current
simulation time when it drains a decoded packet. The queue is bounded/drop-oldest;
drain work is bounded, the operator drains its full configured tracker batch to
avoid leaving pre-barrier commands for later steps. No socket I/O runs in the
physics loop. Receive age must be [0,gimbal timeout=0.2] s; capture age must be
[0,max_measurement_age_s=0.16] s. Future capture time has no positive tolerance.

Validation order after schema checks: packet sequence/capture replay, per-camera
frame replay (valid tracks), freshness, abs(bearings)<89°, feedforward envelope.
Capture cannot decrease globally. Equal capture time is allowed only for a false
tracking packet. Valid frames must advance per camera even if a sender invents
a newer packet/time. Rejected packets do not consume sequence/capture history.
Valid packets consume it **even if Manual authority ignores their motion**.
The shared tracker seq also covers permitted EOT1 FOV commands.

`tracking_valid:false` is an explicit clear/loss with newer packet seq and
fresh source metadata, not an exception to age/schema checks. Same-frame clear
is accepted while fresh. A clear sent long after the last frame may be refused;
silence still expires the measurement. Old imagery must never get a new capture
stamp. Stale/future/replayed data cannot renew motion.

Per physics tick, active measurement expiry clears it and resets PID. Under
automatic policy it sets signal invalid/reason 'tracker data expired' but keeps
mode TRACKER so repeating offset keys do not become manual nudges. The last
submitted movement retains its **original receive time**; PID ticks do not renew
freshness. The downstream 0.2 s timeout / 0.1 s linear decay reaches zero. A
clear/loss under Tracker immediately stops tower and returns Manual. These paths
are intentionally distinct.

## 5. Feedforward estimate and unavailable values

`MeasurementProducer` stores its previous result. FF exists only when both
frames have gyro enabled, identical camera **and exact FOV**, consecutive source
frame sequences, positive capture dt≤0.16 s and fully covered gyro interval.
It rotates the previous ray as a stationary scene through camera rotation,
then computes `(current_angles - predicted_stationary_angles)/dt` in degrees/s.
Each component must be within ±180°/s. This is target line-of-sight angular
motion with measured camera rotation removed, in the camera angular coordinates
of the current observation. Relative translation remains part of that LOS motion;
it is not target world velocity, raw pixels/s, motor rate or autonomous selection.
It does not compensate translation using range or truth.

Missing gyro, a gap, a source/FOV change, a skipped frame, gyro OFF, excessive
interval or excessive FF produces `feedforward_valid:false` and two zeros. The
previous result is still updated for the next estimate. Calling `reset()` drops
it. A stationary target under pure camera rotation should give valid zero FF
when coverage exists; unavailable FF is a different state. The tower accepts a
client's flag subject to schema/envelope; it cannot verify the external estimate.

## 6. Gyro integration and two compensation roles

Gyro samples are payload local x,y,z **rad/s**, with sequence and simulation ns.
`camera_rotation` propagates `dr/dt=-omega×r` using Rodrigues rotations over each
interval; angular rate is linearly interpolated at the interval midpoint. It
requires a baseline at/before start and a sample at/after end. Every crossed
pair must have consecutive seq, strictly increasing timestamps and gap≤0.012 s.
It checks finite used rates, never extrapolates a stale last sample. Equal start
and end returns the ray; backwards time raises ValueError. Behind-camera and
near-singular projections also fail explicitly.

The producer uses capture→capture gyro for **FF estimation**. Separately, the
tower PID with `gyro_enabled:true` uses capture→current simulation time gyro for
**measurement age propagation**. It then adds unfiltered valid FF×capture_age
to the angles. Gyro OFF skips rotation and vehicle angular compensation; valid
external FF can still be used, but this producer itself does not estimate FF
with gyro OFF. A tower interval without coverage raises ValueError: it clears
measurement/PID, submits STOP, increments projection_unavailable and reports the
reason. It does not silently proceed using stale gyro or valid-zero substitution.

For current vehicle rotation compensation, PID estimates joint rates from
measured positions and simulation dt; computes camera joint omega
`(-sin(tilt)*pan_rate, tilt_rate, cos(tilt)*pan_rate)`; subtracts this from latest
payload gyro; projects the residual rotation's apparent image rates. This
compensates vehicle/base rotation, without using vehicle IMU or a translation model.

The optional measurement app buffers 64 gyro samples; its shared producer has
the 0.16 s FF horizon. Selected-video
wall staleness (0.16 s) in the external UI is a silence watchdog, not a sample
clock. It clears when video or matched metadata stops progressing.

## 7. Actual PID, shaping, saturation and resets

This section describes the **default track controller**, `eo_tracking.pid:TrackingPid`
(`"class": "pid"`), with its settings in config/controllers/pid.json. The tower
calls whichever controller config selects; replace it as described in the
[track controller API](track-controller.md). The default is bit-identical to the
PID used before the controller became swappable.

`TrackingPid.update` runs each physics tick with simulation `now,dt`, not only
when a camera frame arrives. Its state comprises integral contribution,
filtered derivative, filtered FF, previous residual, last limit-shaped output,
current residual and saturation flag. Pipeline:

1. Project the bearing, apply gyro capture-age propagation if enabled, add
   unfiltered valid FF×age. Rebuild the **actual target ray** for geometry.
2. Compute the Jacobian and residual vehicle apparent angular rate. For ray r,
   `apparent_rates` derives image-angle rates from `-omega×r`; Jacobian columns
   use pan omega `(-sin(tilt),0,cos(tilt))` and tilt omega `(0,1,0)`.
3. Subtract desired offset angles from predicted bearing. Deadband each
   component to zero when `abs(error) < atan(2*deadband_px*tan(FOV/2)/width)`.
   This is a hard zero region, not subtraction of its width.
4. Derivative is residual change/dt (zero on first update), filtered with
   `alpha=dt/(derivative_filter_s+dt)`. FF is radians/s, filtered with
   `alpha=dt/(feedforward_filter_s+dt)`.
5. Candidate integral contribution is
   `clip(I + ki*error*dt, ±integral_limit_rad_s)`. Image angular demand is
   `-kp*error - candidate_I - kd*filtered_derivative - filtered_FF - vehicle_rate`.
6. Solve the 2×2 Jacobian. Reject `abs(det)<jacobian_min_determinant`; no fallback
   to an unrelated axis sign. Near center/zero tilt J=diag(+1,-1).
7. Clamp joint rates to configured PID caps, then slew from last **downstream
   shaped** output by at most max_acceleration×dt. Apply the supplied downstream
   limit-shape function for state/anti-windup. Any raw-to-final difference over
   1e-10 sets saturated and freezes **both** candidate integrals; no back-calculation.
   Previous residual and filters still update. `pid.output` stores final shaped
   rates; the returned pair is the pre-limit shaped pair, submitted to safety,
   which applies limit shaping again at its actual boundary.

`kp` has units 1/s, `ki` 1/s², `kd` dimensionless; error radians and output rad/s.
The integral bound limits the contribution in rad/s, not accumulated rad·s.
Derivative/FF filters are first-order discrete filters, not fixed-alpha wall
filters. Downstream limit shaping scales only outward motion linearly over the
last 5° to the tilt limit; inward retreat is allowed. Continuous pan has no
active pan limit. Rate commands actuate real Webots joints/motors with torque,
damping/inertia constraints. STOP commands zero velocity demand, not an ideal
position hold or zero instantaneous measured physical velocity.

PID resets on first measurement, camera/FOV/gyro-flag change (`ResetEvent.NEW_SOURCE`),
clear, STOP, projection failure, authority stop or a controller fault (`STOPPED`)
and expiry (`EXPIRED`). Exact FOV changes during zoom
therefore reset history on each new changed-FOV measurement. Offset changes
(`SETPOINT_CHANGED`) reset I/D/FF/error history **but preserve previous output**
for acceleration continuity. External app clears/reset producer on acquisition/source/box/algorithm
change and resets FF history on gyro toggle. These are actual reset rules,
not suggested retuning opportunities.

## 8. Persistent offsets and authority/safety order

Offsets are desired pixel displacement from image center, initially (0,0),
persistent within a run through STOP, clear, manual operation, source/FOV changes
and reacquisition. They are not disk-persisted. Tracker-mode OP1 NUDGE pan +
(joint left) changes image x **negative**; tilt + changes image y positive.
Fine/fast step 2/16 px; clamp independently to ±160 x and ±128 y (0.25 dimension).
R/OFFSET_RESET zeros either authority without changing mode. Desired angles
are `atan(offset/f)` using the active measurement's actual FOV. Offset keys do
not refresh a measurement or move the tower without a fresh track. PID geometry
uses actual bearing, not the offset residual, before setpoint subtraction.

Manual requests are processed first. Mode change, STOP and FREEZE form a batch
barrier; valid tracker packets in that step can consume sequence space but
cannot move. STOP breaks remaining manual processing and consumes its batch's
manual sequence range. See [authority and safety](../concepts/authority-and-safety.md)
for automatic arming, explicit override and clear/reacquisition ordering.
Startup is Manual/zero. The default policy initially arms automatic acquisition; fresh valid tracking acquires it.
Explicit Manual/Tracker, STOP/FREEZE and manual tower commands disarm automatic
acquisition. A fresh false track rearms it, then a later fresh true track can
reacquire. Explicit T resumes independently. No client may bypass motor safety.

## 9. Every tracking setting

Shared settings are in **config/tracking_control.json**; the default PID's own
settings are in **config/controllers/pid.json** (second table). In each file all
keys are required and unknown keys fail.
All are startup settings: restart the rig after editing; restart an external
producer/app for settings it reads. There is no hot config reload. The `gyro_enabled`
measurement flag and manual offsets are runtime inputs, not config edits.
Pairs are JSON arrays [pan/horizontal,tilt/vertical]. Numbers exclude booleans
and NaN/infinity. '+' means finite strictly positive; '≥0' includes zero.

| Key | Default | Type, range / unit | Applied by / effect |
|---|---|---|---|
| measurement_codec | eom2 | nonempty string; valid alias/module:Class | input codec selection; installed encode/decode required |
| gyro_initial_enabled | true | boolean | measurement example app's initial G state; actual packet flag controls core |
| controller | {"class": "pid", "settings": "config/controllers/pid.json"} | object with exactly `class` (`pid` or `module:Class`, a TrackController subclass) and `settings` (project-relative JSON file) | selects the tower's [track controller](track-controller.md); preflight builds it before Webots starts |
| offset_step_px | 2 | + number, px | fine Tracker offset request |
| offset_fast_step_px | 16 | + number ≥fine, px | fast offset request |
| offset_bound_fraction | 0.25 | number (0,0.5), dimensionless | fraction of full width/height, independently clamped |
| max_measurement_age_s | 0.16 | + number, s | core capture freshness; external producer does not invent freshness |
| max_feedforward_interval_s | 0.16 | + number, s | producer consecutive capture interval ceiling |
| max_feedforward_deg_s | 180 | + number, deg/s | producer FF validity and core envelope |
| gyro_history_capacity | 64 | integer 2..100000, samples | tower bounded payload gyro deque |
| gyro_max_gap_s | 0.012 | + number, s | producer/tower gyro interval gap ceiling |
| diagnostic_capacity | 4096 | integer 2..100000, rows | bounded tracking_pid.json history (any controller), old rows replaced |

Default PID settings, **config/controllers/pid.json**, validated by `TrackingPid` itself
(another controller reads its own settings file instead):

| Key | Default | Type, range / unit | Applied by / effect |
|---|---|---|---|
| kp | [8,8] | two + numbers, s⁻¹ | PID proportional residual |
| ki | [0.4,0.4] | two ≥0 numbers, s⁻² | integral contribution growth |
| kd | [0.015,0.015] | two ≥0 numbers, dimensionless | filtered derivative contribution |
| integral_limit_rad_s | 0.1 | + number, rad/s | each integral contribution bound |
| derivative_filter_s | 0.04 | + number, s | derivative filter time constant |
| feedforward_filter_s | 0.08 | + number, s | FF filter time constant in demand, not age prediction |
| max_rate_rad_s | [1.8,1.4] | two + numbers, rad/s; the PID checks ≤motor maxima | PID cap |
| max_acceleration_rad_s2 | [30,24] | two + numbers, rad/s² | PID output slew |
| deadband_px | 1 | ≥0 number, px | angularized hard zero region |
| jacobian_min_determinant | 0.1 | + number, dimensionless | PID singularity threshold |

The loaders enforce the types/ranges above, not arbitrary engineering upper limits
on every positive scalar. The documented results use the supplied values; rerun
affected validation if you change them. These tutorials use the defaults.
Related configuration files: `operator.json` automatic_tracker_authority/loopback/queue/manual
leases/wheel limits/zoom speed; `towers.yaml` (tower type) input envelopes/timeout/decay/limits/
motors; `network.yaml` endpoints/codecs/diagnostics/RTP identity; `pipeline.yaml`
queues/workers/emitter. The app's `tracker.yaml` owns UI/appearance settings,
endpoints and the app's gyro receive buffer; it has no gains, so it cannot tune
the tower's track controller. [Configuration ownership](configuration.md)
and [codec API](codec-api.md) link the rest without duplicating their definitions.

## 10. Diagnostics and runnable evidence

OP1 status exposes measurement validity, authority reason/arming, packet/capture
age, camera/FOV/frame context, offsets (px/deg), the track controller's class
(`controller`), residual and saturation (null when its `status()` reports none),
gyro/FF flags. Absence is null, not zero. `metadata_fresh`
does not alone mean tracking_valid; mode and live measurement also matter.
`tracking_error_deg` is the current image residual, not ground-truth tracking
error. `target_deg` is the temporary Manual nudge destination and is null
throughout tracking. Ground-truth tracking error is offline
([tracking analysis](tracking-debug.md#analysis)).

Output paths under the simulator run:

| File | Evidence |
|---|---|
| operator/operator_summary.json | final status, operator stats, OP1 receiver stats |
| operator/tracking_pid.json | latest bounded rows: sim_time_s, measurement_seq, capture_ns, received_s, error_rad, rates_rad_s, saturated, offset_px, camera_id, horizontal_fov_rad |
| operator/diagnostics.csv | structured network/framing and safety events |
| operator/network_summary.txt | tracker receiver datagrams/accepted/malformed/reasons, pipeline/sender/emitter/shutdown counts |
| operator/queue_stats.csv | bounded capacities, drops, work/errors |

Operator counters (absent means zero) include tracker_valid (semantic input),
tracker_applied (accepted under authority), tracker_ignored_manual, rejected,
tracking_invalid, tracking_expired, projection_unavailable, offset_changes,
authority_auto_tracker, authority_auto_manual, controller_errors (controller
exceptions other than ValueError, failing reset/status) and controller_output_refused
(non-finite, wrong-shape or out-of-envelope rates, never submitted). Manual_valid counts accepted
OP1 sequence/verbs before some semantic refusals. Network receiver 'accepted'
counts decoded/drained packets, not motor acceptance. Projection_unavailable can
occur after tracker_applied if gyro coverage fails. Interpret these layers together.

Run the public [measurement](../tutorials/measurement-control.md) demo for actual-socket acquisition, Manual
refusal, replay/future/unsafe input refusal, clear, expiry/decay, STOP barrier and
final Manual/zero state. Logs retain each phase. For deterministic math/edge cases:

```shell
python -m unittest discover -s tests -p test_tracking_control.py -v
python -m unittest discover -s tests -p test_tracking_offsets.py -v
python -m unittest discover -s tests -p "test_track_controller*.py" -v
python -m unittest discover -s tests -p test_example_controller.py -v
```

The tests exercise stationary-camera-rotation zero FF, true LOS motion, missing
gyro sequence coverage, captured-age propagation, vehicle cancellation, singular/
limited geometry, saturation freezing I, bounded slew, replay/future/overage,
camera/FOV/gyro resets, auto authority/barriers and offset persistence. The
track controller tests cover loading, controller faults and refused output, and
equality of the default PID with pre-refactor golden outputs (exact on Linux,
where they were recorded; floats within 1e-12 elsewhere). An
ideal-plant convergence test does not establish real-hardware fidelity. The optional
[tracker walkthrough](../tutorials/example-tracker.md) verifies the existing
app transport/acquisition/reconnect; numerical tests do not certify target identity.
