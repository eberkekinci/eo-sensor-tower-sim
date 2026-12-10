# Build your own client

Start with the [receive-streams](receive-streams.md) walkthrough, then follow
[measurements](measurement-control.md). Those pages explain setup, terminals,
endpoints, expected responses, outputs and safe shutdown. A tracker says where
the target is (EOM2 captured-frame measurements) and may request zoom (EOT1 FOV).
It never commands motor rates: the tower closes the track loop and refuses EOT1
MOVE, CENTER and STOP on the tracker port.
They use the base editable installation and native transport, so no appearance
library is needed for the synthetic examples.

To relate sensors to each other, for example where the laser lands in an image,
read the **sensor_geometry** stream ([protocol](../reference/protocols.md#sensor-geometry))
rather than copying mounts: it is the frame tree the simulator runs, so a client
adapts when the tower changes. Decode telemetry with the protocol named in
`network.protocol`, so a custom layout reaches the client too
([codec API](../reference/codec-api.md)); the
[operator station](../../example_apps/operator_station/README.md) does both. The
[manual console](../../example_apps/manual_control/README.md) and the
[optional OpenCV tracker](example-tracker.md) are separate external examples:
replace either without importing Webots controller code or reading simulator
truth. To check a tracker against truth offline, record with `--debug-tracking`
and run the [tracking analyser](../how-to/debug-tracking.md).

The copyable sources are [receive_streams.py](../../examples/receive_streams.py),
[control_client.py](../../examples/control_client.py) and their small
[client_common.py](../../examples/client_common.py) helpers. Run from the source
root with its `python`; edit a private copy and coordinate endpoints,
never start two consumers/writers on the same stream.

To build a client, work through these interfaces in order:

1. Open the receive endpoints using the configured SSRC, payload type and image
   dimensions. Keep reassembly buffers bounded, reconstruct every row of each
   RFC 4175 frame and retain its RTP timestamp. Validate metadata CRC/type before
   placing it in a bounded frame-metadata join.
2. Match frames and metadata by session, camera, SSRC and RTP timestamp. Keep
   the metadata sequence, capture simulation time in ns and actual FOV. Drop
   unmatched or incomplete frames and count gaps. Decode the two IMUs, LRF,
   joint feedback and gimbal state using each stream's own sequence.
3. Obtain a manual or appearance-selected pixel location in the matched image.
   Project it using actual FOV and send EOM2 once per new source frame; no new
   capture time on repeats. To change zoom, send an EOT1 FOV request for Camera
   1 or 2; it uses the same tracker sequence space as EOM2.
4. Wait for status to confirm authority. Fresh valid measurements acquire
   Tracker automatically while that policy is armed; under the explicit policy
   the operator grants it with OP1 MODE TRACKER. Check status and measured
   feedback to see whether motion was applied. Keep OP1 status polling separate
   from measurement sending.
5. On target loss/clear send fresh false EOM2, on shutdown request OP1 STOP,
   and ensure stale imagery cannot renew movement. Test hard input loss as well:
   timeout/decay must reach zero. Preserve STOP/Manual barriers and packet order.

Python clients can reuse the pure projection helper. With `meta` obtained from
a matched frame, `root` the checkout Path, `center_px` an actual selected location
and `seq` a coordinated monotonically increasing packet counter:

```python
from eo_tracking.config import load_tracking_config
from eo_tracking.producer import MeasurementProducer
from eo_tracking.measurement import encode

producer = MeasurementProducer(load_tracking_config(root), width=640, height=512)
measurement = producer.measure(seq, meta, center_px, gyro_samples, gyro_enabled=True)
socket_handle.sendto(encode(measurement), tracker_endpoint)
```

Keep the producer between frames; reset on selection/context changes. Do not
call `measure` with an invented target and describe it as appearance tracking.
Without fully covered gyro, FF is unavailable; gyro-enabled core propagation
also requires its own local coverage. For a manually specified demonstration
use gyro_enabled=False as in the finite example. Other-language clients need no
Python/Webots imports: implement [packets](../reference/protocols.md) and
[frames/projection](../reference/frames-and-units.md) with matching units.

Extend the client at its transport/metadata/appearance adapter. Keep devices,
authority, physics, PID/offset state and scheduling in shared core. Changing the
optional appearance algorithm is outside this walkthrough. The example app's
existing code seams are documented in its [README](../../example_apps/tracker/README.md).

Before using a new client, repeat the finite demonstration and inspect
actual refusal messages/counters: valid-but-Manual input, malformed data,
unsupported bearing, capture future/staleness, packet/frame replay,
clear, silence/decay, STOP barrier, explicit resume and final Manual/zero wheels.
Use simulation timestamps/sequences for sensor timing. Use monotonic wall time
only for watchdogs, leases, pacing/latency and local sequence seeding. An
eight-second socket test is not network, tracking accuracy or long-run certification.

With more than one tower ([run two towers](../how-to/use-two-towers.md)), a client talks to one tower
through that tower's OP1 and tracker ports (block k adds k × 1000). A further
tower's frames on sensor_geometry carry its `<tower>/` prefix, and a tower
riding another's sensor head chains through that tower's joints
([frames and units](../reference/frames-and-units.md#more-than-one-tower)).
