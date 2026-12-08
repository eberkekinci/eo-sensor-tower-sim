# Replaceable non-video codecs

RTP/RFC 4175 video packetization is fixed. Non-video records cross these seams:

| Configuration / selection | Required interface | Default / exact class |
|---|---|---|
| network.yaml network.protocol | encode(TelemetryRecord) → iterable of Datagram; clients: decode(bytes, channel) → TelemetryRecord or None | eot1 / eo_network.protocols.eot1:Eot1TelemetryProtocol |
| network.yaml network.command_protocol | decode(bytes) → CommandRequest or None; only tracker FOV requests are accepted | eot1 / eo_network.protocols.eot1:Eot1CommandProtocol |
| tracking_control.json measurement_codec | encode(TrackingMeasurement) → bytes; decode(bytes) → TrackingMeasurement | eom2 / eo_tracking.measurement:Eom2Codec |
| operator.json codec | encode_request/decode_request; encode_status/decode_status | op1 / eo_operator.protocol:Op1Codec |

An installed `module:ClassName` is constructed without arguments. Refresh this
checkout's editable install when adding an installed `src/eo_*` package with
`__init__.py`. Do not export PYTHONPATH. Existing custom modules in controllers/
retain the bootstrap compatibility path. Both peers must agree on layout/units.
Selection occurs at startup; restart relevant processes after editing.

TelemetryRecord has kind, stream, seq (int), sim_time_ns (int), rtp_timestamp
(int) and a neutral values record. Kinds/values: imu/ImuValues (rpy,gyro,accel),
encoder/EncoderValues (pan,tilt), lrf/LrfValues (range,flag),
gimbal_state/GimbalStateValues, camera_metadata/CameraMetadataValues,
sensor_geometry/SensorGeometryValues (version and GeometryFrameValues: name,
parent, translation_m, rotation_xyzw, joint_axis or None), and, debug only,
scene_truth/SceneTruthValues (vehicle and sensor_head WorldPoseValues or None,
SceneTargetValues per target: target_id, target_class, position_m,
yaw_pitch_bank_rad, velocity_m_s, box_centre_m, box_half_size_m, each optional
value None when absent; part_index/part_count when one step spans several
datagrams). The scene Supervisor encodes scene_truth only in
`run_example.py --truth-stream` runs and only the oracle tracker decodes it; the
tower never sees it. A protocol that returns `()` for it is refused by that
launch's preflight. Field names
and SI units match the [protocol reference](protocols.md). Missing optional state
values are None; preserve absence deliberately. `Datagram(payload:bytes,channel=None)`
uses the record stream's endpoint unless channel is named. Optional
`extra_channels()->iterable[str]` declares extra entries which must also exist
under network.outbound.telemetry.vehicle; unknown channels fail. `describe()` is optional.

The telemetry protocol is also the client half. `decode(datagram, channel)`
turns one datagram received on a configured channel (an entry under
network.outbound.telemetry.vehicle or .tower, or a camera name for metadata) back into a
TelemetryRecord, returns None to ignore it, or raises `ProtocolError`. Clients
such as the operator station load the protocol named in network.protocol (or
EO_NETWORK_PROTOCOL) and use its decode, so changing a message's layout changes
it for both peers; `telemetry_decoder()` refuses a protocol without decode
rather than guessing EOT1. `TelemetryProtocolBase.decode` delegates to EOT1, so
a codec that overrides `encode` for a record must override `decode` for it too
(see TimestampedLrfProtocol). EOT1 decodes every telemetry type it encodes.

An encoder can return `()` to intentionally omit a stream, or multiple messages.
Returning None is an error, counted by the consumer with diagnostic context.
`TelemetryProtocolBase.encode(record)` explicitly delegates to default EOT1;
there is **no implicit fallback** for a partially implemented custom encoder.
One encoder instance is shared by independent stream workers: be stateless or
protect state. Keep conversion/encoding/socket work off the simulation loop and
release the GIL for heavy work. A codec must not touch motors, devices, timing,
queues or authority. Disabled metadata does not disable required video.

Trackers never command motor rates. The command seam now matters only for
tracker zoom (FOV) requests: the rig refuses `move`, `stop` and `center` from
the tracker port as `wrong_profile`, whatever codec decoded them.
CommandRequest fields: kind (`move`, `stop`, `center`, `fov`), original sender
seq, pan_rate_rad_s/tilt_rate_rad_s (MOVE), camera_id/fov_rad (FOV). There is no
trusted sender timestamp: the loop stamps receive simulation time. Return None
for recognized/ignored data. Raise `ProtocolError(reason,detail)` for structural
failure; receiver counts its reason. Unexpected custom exceptions become
`protocol_exception` refusals with diagnostic context and the receiver continues.
Do not renumber a stale sender sequence or clamp an unsafe semantic value in
the codec; authority/safety must see and refuse it. Decode success only places
input on the bounded queue; it is not motor acceptance.

Measurement codecs retain capture timestamp/frame identity/FOV and return the
neutral measurement with local received_s stamped later. ValueError becomes
`bad_measurement`; core also re-encodes the built-in record for semantic schema
validation. The measurement adapter passes EOT1-prefixed datagrams to the
command codec, accepts only FOV from it and refuses motion kinds; every other
datagram goes to the measurement codec. A custom command codec does not change
this routing. OP1 replacements implement both pairs and remain loopback;
the console and rig load the selected operator codec. Oversized manual packets
or ValueError requests count as malformed. Operator codec failures/status-send
errors are surfaced by its worker; custom codecs must meet its interface.

`example_compact` remains a deliberately lossy demonstration (float32/degrees,
16-bit sequence/checksum, omitted timing/metadata/scene truth); it is unsuitable
for source cadence or the oracle tracker. The worked timestamp-preserving ELRF codec and live peers are in
[custom-codec walkthrough](../how-to/custom-codecs.md). Unchanged streams delegate
byte-for-byte to EOT1, OP1 safety remains independent, and restoration is verified.
