# Tracker integration

Start with [build a control client](tutorials/build-a-control-client.md),
[receiving streams](tutorials/receive-streams.md) and
[measurement input](tutorials/measurement-control.md) walkthroughs. Trackers
send measurements and may request zoom; they never command motor rates.
The [protocol](reference/protocols.md), [frames](reference/frames-and-units.md),
[shared tracking](reference/tracking-control.md) and
[authority/safety](concepts/authority-and-safety.md) references define behavior.

To relate sensors to each other, for example where the laser lands in an
image, read the **sensor_geometry** stream ([protocol](reference/protocols.md#sensor-geometry))
rather than copying mounts: it is the frame tree the simulator runs, so a client
adapts when the tower changes. Decode telemetry with the protocol named in
network.protocol so a custom layout reaches the client too
([codec API](reference/codec-api.md)). The
[operator station](../example_apps/operator_station/README.md) does both.

The [manual console](../example_apps/manual_control/README.md) and
[optional OpenCV tracker](tutorials/example-tracker.md) are separate
external examples. You can replace either app without importing Webots controller
code or reading Supervisor truth. To check a tracker against truth offline, record with
`--debug-tracking` and run the [tracking analyser](how-to/debug-tracking.md).
