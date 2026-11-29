# External client examples

These applications demonstrate the public network interfaces to the EO test
rig. They run in separate processes and never read Webots devices. Only the
debug oracle tracker reads Supervisor truth, from the debug truth stream. The
simulator retains authority, command validation, timeout/decay, joint-limit
protection and physics.

| App | Demonstrates | Install |
|---|---|---|
| [Manual control](manual_control/README.md) | OP1 requests/status, nudges, vehicle pulses, zoom, offsets and safe stop | `python -m pip install -e .` |
| [OpenCV tracker](tracker/README.md) | Three continuous RTP receivers, selected-camera appearance tracking, capture metadata and EOM2 measurements (never motor rates) | `python -m pip install -e ".[tracker]"` |
| [Oracle tracker](oracle_tracker/README.md) | Debug only: perfect EOM2 measurements from the `--truth-stream` truth (optionally with one injected tracker fault), for the tracking debugger's swap test and validation matrix | `python -m pip install -e ".[tracker]"` |
| [Operator station](operator_station/README.md) | The console and the measurement tracker in one process: terminal commands/status with the LRF range, one video window with symbology and a laser mark from the published sensor geometry, a run timeline | `python -m pip install -e ".[tracker]"` |

Run commands from the checkout with its Python 3.12 `.venv`. Configure Webots
and build the bridge as described in [quick start](../docs/getting-started/installation.md).
All apps share this single editable installation. NumPy/PyYAML are pinned in
the root requirements file; OpenCV has one optional pin in the tracker directory.

```text
Webots cameras/sensors -> bounded pipeline -> RTP + EOT1 metadata/IMU -> tracker
tracker -> EOM2 measurements -> eo_tracking -> authority/safety -> physical motors
manual console <-> OP1 requests/status <-> authority/safety
operator station = tracker + manual console in one process, same interfaces
```

Use one simulator and one video/metadata consumer at a time. Defaults are RTP
5600/5602/5604, camera metadata 5601/5603/5605, payload IMU 5710, tracker input
5820 and OP1 5800, all on localhost. The console can coexist with the tracker.
The operator station replaces both and also binds LRF 5712 and geometry 5715, so run it alone,
not beside either of them or a monitor binding those telemetry ports.
The oracle tracker binds the selected camera's metadata port, geometry 5715 and
scene truth 5716 and sends to 5820: run it instead of the tracker or station.
A monitor binding payload IMU/metadata or a native video receiver will conflict
with the tracker. If someone else is using a port, coordinate with them before
starting another receiver.

To build your own client, replace either example process at the same interfaces.
Receive complete frames, match capture metadata using camera identity and RTP
timestamp, and retain embedded simulation timestamps/sequences. Send EOM2
measurements (and EOT1 FOV requests) for the tower's track controller, or OP1 for
manual requests; trackers never command motor rates. Python clients may reuse
`eo_tracking.producer.MeasurementProducer`; other languages implement the same wire contract. No Webots controller import
is needed. Start with [tracker integration](../docs/tutorials/build-a-control-client.md),
[packet contract](../docs/reference/protocols.md), [architecture](../docs/concepts/architecture.md)
and [shared tracking reference](../docs/reference/tracking-control.md).
See the [client tutorial](../docs/tutorials/build-a-control-client.md) and [focused snippets](../examples/README.md) for complete socket/safety demonstrations.
