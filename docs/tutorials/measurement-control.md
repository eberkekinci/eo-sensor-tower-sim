# Send captured-frame measurements

Complete [installation](../getting-started/installation.md); no OpenCV extra is
needed. Open both terminals at the source directory and use its `python`.
Run one rig and one tracker writer. Stop any tracker or monitor you started:
this demo receives metadata on 5601/5603/5605 and gimbal state on 5714, sends
tracker input to 5820, and uses OP1 5800 for status, authority and STOP. Keep the
manual console closed during the demo so its commands do not compete with the
scripted sequence.

This is a **synthetic demonstration**, not object tracking. It manually supplies
pixel (328,260), slightly right/below center, against live frame metadata. The
constant pixel does not change as the camera turns. A real client must use a
complete matched image and its actual target location; first follow
[receiving streams](receive-streams.md). No truth or automatic target selection
is involved. Gyro is explicitly OFF and feedforward unavailable (false, zeros).

Terminal 1:

```shell
python examples/control_client.py --output outputs/measurement_client_NEW
```

Wait for READY. Terminal 2, promptly:

```shell
python scripts/run_example.py single_drone --headless --quit --duration 15 --output outputs/measurement_rig_NEW
```

The client prints phase transitions in **simulation seconds relative to first
status**. OP1 replies can lag the request; it waits for advancing status rather
than treating UDP replies as ACKs. Expected phases:

| Relative s | What the client sends / expected result |
|---:|---|
| 0–1 | explicit Manual, valid EOM2 → counted valid but ignored, zero rates |
| 1–1.5 | fresh false track → arm automatic acquisition |
| 1.5–3 | fresh true frames → automatic Tracker, negative pan / positive tilt |
| 3–4.5 | identical replay, future capture, 89° unsupported bearing, malformed packet and stale capture → refusals; silence expires then decays to zero |
| 4.5–5.3 | fresh Camera 2 metadata → resumed valid measurement, new camera/FOV context |
| 5.4 | fresh false track → clear/loss, Manual and tower STOP |
| 6–7 | OP1 STOP, then fresh true data → Manual barrier ignores motion |
| 7.05–7.2 | replayed manual seq refused; explicit Tracker grant |
| 7.5–8.7 | fresh true frames apply again |
| 9–10 | OP1 STOP → final Manual, zero tower demands and zero wheels |

Expected exit 0 and every `control.json` check true. Continued commanded motion
in Manual/after final STOP, no timeout_decay state, or failure to switch camera
context indicates a failed check. `control.json` records the sent events,
received status and gimbal observations. Rig `operator_summary.json` should show tracker_applied>0,
tracker_ignored_manual>0, authority_auto_tracker/manual>0, tracking_invalid>0,
tracking_expired>0, rejected≥5 and final Manual/zero wheels. Network summary
must count the deliberate bad_measurement framing refusal; this is an expected
injected diagnostic, not clean-input packet corruption. Check the warning
messages in client statuses for replay, stale/future and unsupported bearing.
Decode/valid/applied counters describe different boundaries.

For visible inspection add `--slow` to the client, omit rig `--headless`, and
use `--duration 45 --quit` with fresh names. Before looking: during motion the
head should slew right/down gently, settle after silence, stay stopped through
the STOP-barrier phase despite fresh packets, resume on explicit Tracker, then
stop. A jump, reverse image-axis response, or motion through the STOP barrier
indicates a problem with the demonstration. The underlying geometry is the same
as in the shipped example.

The exact [EOM2 schema](../reference/protocols.md#eom2-captured-frame-measurements)
requires capture ns/frame seq/camera/**actual** FOV copied from metadata; packet
seq is separate. Position errors are degrees, FF degrees/s, FOV radians. A Python
client may use `MeasurementProducer.measure` then `measurement.encode`. Do not
stamp an old frame with receive time. Clear against fresh metadata; stale clear
can be refused. Silence and explicit loss have different authority behavior.
For gyro ON/valid FF, follow the [coverage and FF contract](../reference/tracking-control.md)
or the [appearance app walkthrough](example-tracker.md).

Trackers may also request zoom. An EOT1 FOV request applies only under Tracker
authority, like a measurement. With a rig and a manual console running, press T
in the console, wait for Tracker status, then send one request from a third
terminal:

```shell
python scripts/eo_net_command_client.py fov --camera 1 --degrees 60
```

The camera then slews at the configured rate to the allowed preset; a camera
configured with a fixed FOV and a camera the tower does not carry are refused. The CLI persists its sequence in the system temporary folder
per checkout name: `--reset-sequence` is safe only after a rig restart, and one
tracker writer should own the sequence. EOT1 MOVE, CENTER and STOP are refused
on the tracker port with `wrong_profile`; `inject-bad` demonstrates those refusals.

On completion the client independently sends OP1 STOP in cleanup; the finite
rig exits separately. For interruption Ctrl+C the client (cleanup sends STOP),
then the owned launcher; do not count interrupted evidence as a pass. For a
hard client crash the rig still times out/decays. No config changes need restore.
Wrong-profile error → the client sent EOT1 motion, which trackers may not send; no status → inspect rig log
and ports; stale/replayed refusal → retain original source time and use one
coordinated increasing sender sequence. Restart both for a new clean sequence.

With more than one tower ([run two towers](../how-to/use-two-towers.md)), send measurements to the
tracker port of the tower that carries the measured camera: block k adds
k × 1000 (tower_b: 6820).
