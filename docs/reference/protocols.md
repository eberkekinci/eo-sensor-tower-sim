# Network protocol reference

This page defines the network formats. [Frames and units](frames-and-units.md)
defines spatial meaning; [tracking control](tracking-control.md) defines EOM2
validation/control. All samples use **Webots simulation time**. Wall arrival is
delivery evidence, never the sampling clock. Truth/diagnostics are local files,
with no UDP truth/diagnostic protocol. Every camera the tower carries always
streams; a catalog camera on no tower has no stream.

## Endpoints and clocks

Defaults are IPv4 UDP on 127.0.0.1. `config/network.yaml` owns video/telemetry and
tracker input; `config/operator.json` owns OP1. Each receiver must exclusively
own its endpoints. UDP sends have no acknowledgement of motor application.

| Direction from rig | Stream | Port | Baseline cadence / format |
|---|---|---:|---|
| out | cam1 video / metadata | 5600 / 5601 | 25 Hz / RTP and EOT1 type 6 |
| out | cam2 video / metadata | 5602 / 5603 | 25 Hz / RTP and EOT1 type 6 |
| out | cam3 video / metadata | 5604 / 5605 | 25 Hz / RTP and EOT1 type 6 |
| out | payload_imu | 5710 | 125 Hz / EOT1 type 1 |
| out | vehicle_imu | 5711 | 125 Hz / EOT1 type 2 |
| out | lrf_range | 5712 | 25 Hz / EOT1 type 3 |
| out | pan_tilt_state | 5713 | 125 Hz / EOT1 type 4 |
| out | gimbal_state | 5714 | 125 Hz / EOT1 type 5 |
| out | sensor_geometry | 5715 | every `period_s` (1 s) / EOT1 type 7 |
| out (debug only) | scene_truth | 5716 | 125 Hz, only with `run_example.py --truth-stream` / EOT1 type 8 ([scene truth](#scene-truth-debug-only)) |
| in | tracker input | 5820 | EOM2 measurements; EOT1 FOV requests only |
| request/reply | manual | 5800 | OP1 requests and JSON status, loopback only |

These are port block 0's ports, which the first tower uses. Each tower has its own
payload_imu, lrf_range, pan_tilt_state, gimbal_state, tracker input and OP1 ports:
tower k (its `port_block` in `config/towers.yaml`) adds k × `network.port_block_step`
(1000) to each. vehicle_imu, sensor_geometry and scene_truth are one per vehicle,
and each further tower gets a copy on the port plus k × 1000 (tower_b: 6711, 6715
and 6716). The vehicle_imu copies are the same datagrams; each block's
sensor_geometry carries that tower's frame tree ([sensor geometry](#sensor-geometry)); with
`--truth-stream`, each scene_truth copy carries that tower's own sensor head ([scene truth](#scene-truth-debug-only)). A
camera keeps its video and metadata ports on whichever tower carries it; a camera
on no tower has no stream. Every port must be distinct; preflight and the tower
controller refuse a collision. A copied tower sends the same messages as port
block 0 (same stream names and message types); the port identifies the tower.
Its frames in sensor_geometry carry the `<tower>/` prefix (`tower_b/sensor_head`).
OP1 DRIVE is accepted only by the first tower's port; another tower refuses it
and names that port.

Samples start at 8 ms (125 Hz) or 40 ms (25 Hz). Acquisition/metadata streams
start at sequence 0; gimbal_state starts at 1. sensor_geometry starts at
sequence 1 on the first step (8 ms) and repeats every `period_s` on the step grid. Each output stream
has its own uint64 sequence; the camera metadata sequence counts source frames,
not RTP packets. Dropped samples leave gaps. Measure cadence with differences of
`sim_time_ns`; do not divide received count by wall duration. A new simulation
run restarts time/sequences: discard old joins/history and start a new session.

All RTP timestamps, including telemetry's header field, use
`(epoch_offset_ticks + floor((sim_time_ns * clock_rate_hz + 500000000) / 1000000000)) mod 2^32`.
Defaults are 90,000 Hz, epoch offset 0; 40 ms = 3,600 ticks and 8 ms = 720 ticks.
`eo_network.rtp_clock.RtpClock.ticks_for_ns` implements this exact integer rule.
Timestamp wrap occurs about every 13.26 hours. `unwrap(previous, wrapped)` extends
the timestamp to the nearest cycle (unambiguous forward progress below 2^31
ticks, about 6.63 hours). Reordering can yield an earlier unwrapped value; do
not treat that as new data. Retain simulation nanoseconds for long-lived identity.

## Video and matched frame metadata

The fixed transport is RTP v2 / RFC 4175 uncompressed YCbCr 4:2:2, 8 bits/component,
90 kHz, dynamic payload type 96, progressive 640 × 512. Default SSRCs:
Camera 1 `0x0E051001`, Camera 2 `0x0E051002`, Camera 3 `0x0E051003`.
The generated per-camera SDP files live in a run's `operator/` directory.

Webots acquisition is BGRA8; the worker/native bridge converts it. Reconstructed
memory is tightly packed **Y0 Cb Y1 Cr**, four bytes per two horizontal pixels,
640 × 512 × 2 = 655,360 bytes/frame, row-major, top-left origin. This is YUYV,
not RGB or BGRA. A camera whose catalog `output` is `rgb` (cam1 as shipped)
preserves color, pixel_code 1; a `grayscale_app_level` camera (cam2 and cam3 as
shipped) has grayscale luma and all chroma bytes 128, pixel_code 2. Decide color
from pixel_code or the catalog, not from the camera ID. Luma is full-range BT.601 Q8:
`Y=(77R+150G+29B)>>8`. Cb/Cr use clamped Q8 rows (-43,-85,128) and
(128,-107,-21), bias 128, with chroma averaged across the pixel pair. SDP says
`bt601_5`; consumers must also honor the implementation's full 0–255 range.
`yuyv[:, :, 0]` for a uint8 `(512,640,2)` array is the monochrome plane.
The optional tracker UI uses OpenCV's existing YUYV conversion for display;
do not infer a new color calibration from that display.

Each frame has one RTP timestamp across its packets. RTP packet sequence is
16 bits plus RFC 4175's extended high sequence field; it counts packets and
wraps independently of frame sequence. The final packet sets RTP marker. Parse
RTP plus RFC 4175 extended sequence and scan-line length/line/offset/continuation
headers; place pixel groups at their declared row/offset. Marker alone does
not prove completeness: require every pixel group exactly once. Reuse the
existing native reassembler rather than concatenating UDP payloads.

Join a complete native frame to its EOT1 metadata by **session, configured
camera/SSRC, and exact wrapped RTP timestamp**; validate payload type, dimensions
and pixel code. The native example receiver checks SSRC/PT before exposing a
frame, so its camera identity supplies the verified SSRC. Never pair a frame
with the newest metadata just because it arrived nearby. Sidecars follow the
successful video send, but worker/socket ordering is asynchronous. Keep bounded
pending frames and metadata, wait for either arrival order, expire unmatched
items, count losses, and do not fabricate metadata or reuse another FOV.
Within a short bounded join, raw timestamp equality works across wrap; across
many hours include capture time/session and purge old entries.

Metadata `seq`/`sim_time_ns` become EOM2 `frame_seq`/`sim_time_ns`. Horizontal
FOV is the active actuator-registry value read by the video sender worker after
sending that frame, including intermediate zoom values, rather than the requested
preset. It is **not a capture-time FOV snapshot** in RawFrame: during slew or
backlog it may be newer than the capture stamp. Use the matched sidecar value
and account for this timing difference when interpreting the optics.
Commandable cameras (all three as shipped) slew at 10°/s; a fixed camera stays fixed.
Metadata/video loss can be independent; drop a frame that cannot be matched.
The native receiver bounds reordering/in-progress frames and counts malformed,
duplicate, reordered, lost, expired, incomplete and evicted data. A live client
can also replace old complete frames in a capacity-one display slot; count this
separately from packet loss. Idle UDP receive timeouts are not packet loss.

## EOT1 framing

All EOT1 numbers are big-endian, tightly packed; floats are IEEE-754 float64.
One datagram is one message. The 32-byte header is `!4sBBHQQII`:

| Offset | Type | Meaning |
|---:|---|---|
| 0 | bytes[4] | ASCII EOT1 |
| 4 | uint8 | version 2 |
| 5 | uint8 | message type below |
| 6 | uint16 | payload bytes, excludes header |
| 8 | uint64 | source stream sequence |
| 16 | uint64 | source simulation nanoseconds |
| 24 | uint32 | same instant on RTP clock |
| 28 | uint32 | zlib/IEEE CRC32 of header with these four bytes zero + payload |

Reject wrong magic/version/type, bad CRC, truncated/trailing data and wrong
payload size (types 7 and 8 are variable length and validated by their own decoders). `wire.decode` validates framing; the type-specific decoder validates
size. Neither generic decoder establishes semantic plausibility or freshness.
Stream identity and control validation are additional checks.

| Type | Payload struct | Bytes payload / total |
|---|---|---:|
| 1 payload IMU, 2 vehicle IMU | `!9d` | 72 / 104 |
| 3 LRF | `!dB` | 9 / 41 |
| 4 pan/tilt feedback | `!2d` | 16 / 48 |
| 5 gimbal state | `!10d4BqII` | 100 / 132 |
| 6 camera metadata | `!BBHHdIB` | 19 / 51 |
| 7 sensor geometry | variable, below | 5 + frames / one datagram |
| 8 scene truth (debug only) | variable, [below](#scene-truth-debug-only) | at most 1358 / 1390 |
| 16 command | `!BBH3d` | 28 / 60 |

### Sensor geometry

The tower's frame tree, so clients never hard-code mounts. It is built from
config/towers.yaml and config/sensors.yaml, the same values the launcher writes
into the world the simulator runs; change the structure there and every client
that reads this stream follows. Payload (all big-endian):

| Field | Type | Meaning |
|---|---|---|
| version | uint32 | CRC32 of the frame tree; changes whenever any frame changes |
| count | uint8 | frames that follow, 1..64; parents precede children |
| per frame: name, parent | uint8 length + ASCII | printable, 1..64 bytes each; frame names from [frames](frames-and-units.md) |
| per frame: flags | uint8 | bit 0 set: revolute joint (axis follows); other bits must be 0 |
| per frame: translation | 3 × float64 | metres, child origin in the parent frame |
| per frame: rotation | 4 × float64 | unit quaternion x, y, z, w, parent to child |
| per frame: axis | 3 × float64 | only when bit 0 is set: unit joint axis in the frame's axes |

The shipped tree is tower_base ← vehicle, pan ← tower_base (joint +Z),
tilt ← pan (joint +Y), sensor_head ← tilt, cam1/cam2/cam3/
payload_imu/lrf_range ← sensor_head and vehicle_imu ← vehicle. A frame's pose in
its parent is translation then rotation, then for a joint a rotation about its
axis by the angle of the same name on pan_tilt_state (`pan`, `tilt`). Compose
up the parents to relate any two frames; camera and LRF boresight is local +X.
With more than one tower, each port block's message carries that tower's tree:
its frames, every frame up its chain to `vehicle` and `vehicle_imu`, with its own
version (the full tree of three towers does not fit one datagram; with one tower
the tree is unchanged). A further tower's frames carry its `<tower>/` prefix
and its `tower_base` parent is its mount parent: `vehicle`, another tower's
`tower_base` (fixed on it) or another tower's `sensor_head` (riding it, so the
chain passes through that tower's joints, whose angles are on that tower's
pan_tilt_state). See [frames and units](frames-and-units.md#more-than-one-tower).
Decoders reject bad lengths, names, flags and non-finite values; the CRC covers
the whole datagram as for every EOT1 message.

### Scene truth (debug only)

Simulator truth for the [oracle tracker](../../example_apps/oracle_tracker/README.md).
The scene Supervisor sends it, never the tower, and the tower never receives or
reads it. It is off unless the simulator is launched with
`run_example.py --truth-stream` (which implies `--debug-tracking`). The
`network.outbound.telemetry.vehicle.scene_truth` entry gives only the port: `enabled`
must stay false, and preflight refuses `enabled: true` without the flag. With the
flag, preflight refuses a destination port on loopback that another process
holds, and a telemetry protocol that transmits nothing for this record.

With more than one tower, each further tower's copy goes to the scene_truth port
plus its port block × `network.port_block_step` (tower_b: 6716). A copy is the
same message, with that tower's sensor head in the `sensor_head` field, so an
oracle on any tower reads it unchanged.

One message per simulation step (from step 0), header sequence = step index,
header time = the step's simulation time. The values are that step's
ground_truth.csv row, so the [truth timing rule](tracking-debug.md#truth-timing-rule)
applies unchanged: a frame captured at step k shows fleet targets as in row k-1
and the vehicle, sensor head, cars and pedestrians as in row k. A step with more
than 8 targets is split into parts, in target order; every part repeats the poses,
so each datagram stays at or below 1390 bytes (the UDP limit is 1472). Payload:

| Field | Type | Meaning |
|---|---|---|
| part index, part count | 2 × uint8 | this datagram's part, 0-based, of the step's parts (1..255) |
| total targets | uint16 | targets in the whole step |
| targets here | uint8 | targets in this part, 0..8 |
| pose flags | uint8 | bit 0: vehicle pose follows; bit 1: sensor-head pose follows; other bits 0 |
| vehicle, sensor head | 7 × float64 each, if flagged | world translation (m), then unit quaternion x, y, z, w (world from body) |
| per target: id | uint8 length + ASCII | as in truth_targets.json, printable, 1..32 bytes |
| per target: class, flags | 2 × uint8 | class 1 fleet, 2 traffic, 3 pedestrian; flags bit 0: velocity valid, bit 1: box valid |
| per target: position | 3 × float64 | world, m: the target frame's origin |
| per target: yaw, pitch, bank | 3 × float64 | rad, `R = Rz(yaw) Ry(pitch) Rx(bank)`; cars and pedestrians are level |
| per target: velocity | 3 × float64 | m/s, the scenario model's analytic velocity (fleet only; zero when not valid) |
| per target: box centre, half size | 6 × float64 | m, collision-shape box in the target's frame (zero when not valid) |

`eo_network.protocol.SceneTruthValues` (with `WorldPoseValues` and
`SceneTargetValues`) is the record a [custom codec](codec-api.md) encodes and
decodes. Decoders reject bad lengths, part numbers, ids, codes, flags and
non-finite values. Sender drops (a full queue) show as gaps in the sequence and
are counted in scene_summary.txt (`truth_stream_*`).

### IMUs, LRF and feedback

IMU float order: roll, pitch, yaw (rad); angular rate x,y,z (rad/s);
acceleration x,y,z (m/s²). Orientation comes from Webots InertialUnit in the
world ENU convention; gyro/accelerometer vectors are in their local device
frames. Acceleration includes gravity as reported by the device. The payload
frame follows both joints; the vehicle frame does not. These are measurements,
with no validity bits or artificial range clamp on the wire. Reject nonfinite
IMU/feedback values in consumers that require finite data; do not reinterpret
zeros as missing. Vehicle and payload values are never interchangeable.

LRF order: float64 `range_m`, uint8 `in_configured_range` (sender emits 0/1).
Configured range is [0,2000] m, resolution 0.05 m, noise off. False means the
device return was outside its configured range; infinity can be represented.
Retain the flag and value together. Generic EOT1 decoding converts the flag to
bool; it does not reject other nonzero flag bytes or clamp a return.

Feedback order: float64 `pan_rad`, `tilt_rad`. Pan is continuous/unwrapped in
current operator worlds; tilt limits are ±π/3. Use embedded time differences
for derived rates, preserving joint signs. No modulo pan normalization is applied.

### Camera metadata fields, in order

| Type | Field | Meaning / sender range |
|---|---|---|
| uint8 | camera_id | 1, 2, 3 |
| uint8 | pixel_code | 1 color YUYV422, 2 monochrome YUYV422 |
| uint16 each | width_px, height_px | 640, 512 |
| float64 | active_fov_rad | actual horizontal FOV, 0 < FOV < π |
| uint32 | ssrc | configured RTP stream identity |
| uint8 | payload_type | configured dynamic RTP PT, 96 by default |

Source sequence and capture time live in the header. As shipped, camera 1's FOV
envelope is 50°–90° with presets 60/70/80°; camera 2 is 25°–55° with 30/40/50°
presets; camera 3 is 5°–10° with 6/8/10° presets, default 8°. Metadata is geometry, not a target.

### Gimbal state fields, in order

| Payload offset | Type | Field / units |
|---:|---|---|
| 0, 8 | float64 | pan_position_rad, tilt_position_rad |
| 16, 24 | float64 | pan_rate_cmd_rad_s, tilt_rate_cmd_rad_s |
| 32, 40 | float64 | pan_rate_meas_rad_s, tilt_rate_meas_rad_s |
| 48 | float64 | command_age_s, since last accepted movement reception |
| 56, 64, 72 | float64 | active_fov_cam1_rad, active_fov_cam2_rad, active_fov_cam3_rad |
| 80, 81 | uint8 | pan_limit_state, tilt_limit_state |
| 82 | uint8 | safety_state |
| 83 | uint8 mask | bit 0 pan measured rate present, bit 1 tilt rate present, bit 2 age present |
| 84 | int64 | last_accepted_seq; -1 means absent |
| 92, 96 | uint32 | accepted_commands, rejected_commands |

An active_fov slot whose camera is not on this tower carries NaN (the wire keeps
all three slots). Version 2 added active_fov_cam3_rad; a version-1 receiver
rejects every version-2 datagram as `bad_version`, so update receivers with
the simulator. Absent optional doubles occupy zero bytes interpreted as numeric 0.0; consult
the mask to distinguish absence from a measured zero. Python decoder returns
None for absent values. Limit codes: 0 ok, 1 approach_min, 2 at_min,
3 approach_max, 4 at_max. Safety: 0 startup_zero, 1 active, 2 timeout_decay,
3 timed_out, 4 stopped, 5 centering. Encoder fallback 255 means unknown enum.
Rates are physical joint senses; commanded rates stay inside motor envelopes.
Measured rates are finite differences and can differ due to dynamics.

These counters/sequence describe the **internal safety stream**, renumbered
after authority arbitration. They are not EOM2/EOT1 sender acknowledgements.
Upstream refusals appear in operator/network diagnostics, not necessarily in
`rejected_commands` here. Preserve each sequence namespace separately.

### EOT1 commands (tracker port: FOV only)

Trackers never command motor rates. On the tracker port the rig accepts EOM2
measurements and EOT1 **FOV** requests only; EOT1 MOVE, STOP and CENTER decode
but are always refused as `wrong_profile` (counted in the network summary's
inbound reasons) and never reach authority or the motors. The command kinds keep
their wire numbers so existing encoders and decoders stay compatible. The tower's
internal motion commands (from its track controller and manual console) use the
safety layer directly, not this wire format.

Payload order: uint8 opcode, uint8 camera_id, uint16 reserved (encoder writes
zero; decoder ignores it), float64 pan_rate_rad_s, tilt_rate_rad_s, fov_rad.
Unused fields are zero when encoded normally. Opcodes: 1 MOVE, 2 STOP, 3 CENTER
(all refused from trackers), 4 FOV (a carried, commandable camera's configured
preset only).
OP1 STOP independently stops tower and wheels and returns Manual.

FOV must match an eligible preset within 1e-6 rad. Requests for a camera
configured with a fixed FOV are refused, and so are requests naming a camera that is not
on this tower (`unknown_camera`, "is not on this tower").
FOV is subject to Tracker authority, like measurements. EOT1 FOV and EOM2 share
one monotonic tracker sequence space. Invalid packets do not consume it;
valid-but-ignored Manual packets do. Prefer sequences below 2^63 to remain
representable in signed diagnostic fields.
Coordinate one writer per stream; restarting at 1 during a run is a replay. The
CLI persists sequence state; its `--reset-sequence` is appropriate only after
restarting the rig.

EOT1 sender timestamp/rtp_timestamp do **not** determine freshness. The
simulation loop stamps queue drainage with receive simulation time. A packet
delayed in a network cannot be recognized as old from EOT1 source time; avoid
replay/backlogs.

## EOM2 captured-frame measurements

One JSON object per datagram, protocol string EOM2. The encoder uses compact
ASCII JSON; decoder rejects missing/unknown keys (including `received_s`).
Integers cannot be JSON booleans; numeric quantities must be finite JSON numbers.

| Field | Type / range | Unit and source |
|---|---|---|
| protocol | string EOM2 | interface identity |
| seq | integer [0,2^63) | sender packet order, restart-safe, strictly newer |
| frame_seq | integer [0,2^63) | matched metadata header seq; newer per camera for valid tracks |
| sim_time_ns | integer [0,2^63) | matched frame capture simulation ns |
| camera_id | integer 1..3 | matched camera |
| horizontal_fov_rad | number (0,π) | matched actual horizontal FOV, radians |
| tracking_valid | boolean | target available; false explicitly clears/loses |
| feedforward_valid | boolean | whether the two angular velocity estimates exist |
| gyro_enabled | boolean | request core gyro age/vehicle-rotation compensation |
| position_error_x/y | number, abs < 89 | angular bearing from optical center; degrees, right/down positive |
| speed_feedforward_x/y | number, abs ≤ 180 default | target LOS angular motion with measured camera rotation removed, deg/s |

When feedforward is unavailable set its flag false **and both values to zero**.
This is not a valid zero-motion estimate. Tracking false still needs fresh,
well-formed fields and a valid camera/FOV. An invalidation may reuse the last
capture/frame with a newer packet seq if still fresh; once old, send false
against newly matched metadata. Do not fabricate capture time to refresh old data.

The codec checks schema, numeric bounds, camera/FOV and unavailable-feedforward
zeros. Control additionally checks replay, capture age [0,0.16] s, reception age
[0,0.2] s, bearings and feedforward bounds, even for invalidations. Capture time
cannot go backwards globally; valid tracking must strictly advance it. Valid
frame sequences strictly increase per camera. Rejected packets do not refresh
motion. The rig does not independently join EOM2 back to outbound frames or
cross-check its FOV against a stored capture: the client owns truthful metadata.
A measurement whose camera_id names a camera that is not on this tower is
refused ("EOM2 camera_id N is not on this tower") and counted as rejected.

See [projection and gyro semantics](tracking-control.md),
[authority ordering](../concepts/authority-and-safety.md) and the separate
[measurement](../tutorials/measurement-control.md) walkthrough. EOM2 is not a
motor-rate request; the tower's track controller turns it into rates.

## OP1 manual requests and status

ASCII whitespace-delimited `OP1 <seq> <VERB> [args]`; seq uint64, strictly newer
than last accepted manual sequence. This sequence is independent of tracker and
safety sequences. Default maximum request size is 256 bytes. Malformed requests
are counted and receive no status reply. Fresh requests, including PING, update
the manual connection lease (0.3 s). The console sends PING at 20 Hz.

| Verb | Exact args | Meaning |
|---|---|---|
| PING | none | request current status; no motion renewal |
| MODE | MANUAL or TRACKER | explicit authority; mode change stops tower and barriers current tracker batch |
| STOP | none | zero tower/wheels, Manual, acquisition barrier |
| FREEZE | none | zero tower, Manual, acquisition barrier; wheels independent |
| HALT | none | zero wheels only |
| CENTER | none | Manual only, controlled shortest forward heading / tilt zero |
| NUDGE | pan or tilt; -1 or 1; fine or fast | Manual finite joint nudge; Tracker persistent image offset |
| OFFSET_RESET | none | reset image offsets in measurement mode, either authority |
| DRIVE | throttle or turn; -1 or 1; fine or fast | renew bounded vehicle pulse from reception time |
| ZOOM | 1, 2 or 3; -1 or 1 | previous/wider (-1) or next/narrower (+1) configured FOV preset |

NUDGE signs are joint signs (pan + left; tilt + down). In Tracker mode pan +
moves desired image x left. DRIVE throttle + is forward, turn + is left.
State replies are compact ASCII JSON to the request's source address. A reply
is the last **published** status; it may precede application of that request.
Wait for advancing simulation time and the desired condition. There is no
transaction ACK. PING replies can be observed without renewing tracker movement.

Core OP1 fields (numbers are finite; nullable fields use JSON null):

| Field | Type / meaning |
|---|---|
| protocol, sim_time_s | OP1 string; simulation seconds |
| mode, manual_seq, tracker_age_s | MANUAL/TRACKER; uint64 or null; tracker reception age seconds or null |
| pan_deg, tilt_deg | measured angles in degrees; pan unwrapped |
| target_deg | two numbers or null; temporary Manual nudge destination, not tracking truth/error |
| wheel_rates_rad_s | left/right commanded wheel rates |
| message, notice | string; object {seq integer, level info/warning, text string} |
| manual_age_s | seconds or null |
| active_camera_id | selected measurement context camera or null before the first measurement |
| actual_fov_deg, requested_fov_deg | objects keyed "1","2","3", number degrees |
| commanded_rate_deg_s | two numbers, pan/tilt, safety report |
| centering, safety_state | boolean; enum string matching safety codes |
| identity | object {world, build, profile, run}, all strings, actual runtime/output identity |
| endpoints | object {manual, tracker}, host:port strings |
| health | object described below |

Measurement-mode extension fields:

| Field | Type / meaning |
|---|---|
| tracking_valid | boolean: active fresh measurement under Tracker authority |
| authority_policy, authority_reason | AUTOMATIC/EXPLICIT string; reason string |
| auto_tracker_armed, tracker_signal_valid | booleans; acquisition policy state / last accepted validity |
| tracker_packet_age_s | seconds or null, since last accepted measurement reception |
| offset_px, offset_bounds_px | two numbers; desired image displacement / positive bounds |
| offset_deg | two angular numbers or null without context |
| camera_id, horizontal_fov_rad | context camera integer or null; actual FOV number or null |
| metadata_capture_ns, metadata_age_s, metadata_fresh | integer ns or null; seconds or null; boolean |
| tracking_error_deg | two numbers, the track controller's current residual from its `status()`, or null when it reports none; not Supervisor tracking error |
| pid_saturated | boolean, any raw-to-downstream constraint, from the track controller's `status()`; null when it reports none |
| controller | string, the tower's track controller class as `module:Class` (default `eo_tracking.pid:TrackingPid`) |
| tracking_frame_seq | source metadata sequence or null |
| gyro_enabled, feedforward_valid | context booleans or null |

Health is a roughly 1 Hz snapshot: integer streams_active/streams_expected,
queue_drops, consumer_errors, max_queue_depth/max_queue_capacity,
malformed_inputs (includes overflow), video_frames_sent,
telemetry_datagrams_sent, and warning string. It is not an ACK or per-stream
loss metric. Without measurements some extension fields are absent; clients
must handle absence, null and zero distinctly. OP1 decoding checks only protocol
and numeric sim_time_s at the codec boundary; applications validate what they use.

## Loss and validation policy

No retransmission is provided. Track per-stream sequence gaps, duplicates and
reorder separately. Discard stale/replayed input; do not renumber received data.
Camera queues drop oldest, command queues are bounded and latest valid input
wins downstream. A successful decode or UDP send does not prove authority or
application. Use status, diagnostics, PID history and actual feedback.
The worked [receiver](../tutorials/receive-streams.md) verifies complete video,
metadata identity, every non-video decoder and exact embedded cadence on sockets.
The [codec API](codec-api.md) describes replacement boundaries and error counters.
