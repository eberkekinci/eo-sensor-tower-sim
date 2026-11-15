# Focused external integration examples

These finite clients use the base editable installation; no OpenCV or Webots
device/Controller import is needed. Use the source root and `.venv/bin/python`.
Start the client before its matching finite rig. They refuse existing outputs.

| Example | Walkthrough / purpose |
|---|---|
| receive_streams.py | [Complete frames, matched metadata and every telemetry stream](../docs/tutorials/receive-streams.md) |
| control_client.py --mode measurements | [Synthetic manual pixel measurements and safety](../docs/tutorials/measurement-control.md) |
| control_client.py --mode rates | [Direct rates, explicit authority and safety](../docs/tutorials/rate-control.md) |
| codec_fixture.py prepare/restore | [Isolated ELRF/ERAT encoder/decoder substitution and exact restoration](../docs/how-to/custom-codecs.md) |
| client_common.py | Bounded verified frame join, exclusive sockets and OP1 status peer |

Run one receiver/writer per endpoint. Sensor timing comes from embedded
simulation ns/sequence; monotonic wall time is only a timeout/lease/order seed.
The measurement example uses a fixed, synthetic pixel; it does not
track an object or read Supervisor truth. [Build your own client](../docs/tutorials/build-a-control-client.md)
explains replacing it with your independently supplied measurement. Full apps
remain under [example_apps](../example_apps/README.md). These examples do not
establish long-run pacing, tracking accuracy or release readiness.
