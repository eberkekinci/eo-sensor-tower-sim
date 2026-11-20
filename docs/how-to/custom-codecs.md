# Work a custom encoder/decoder pair and restore defaults

Finish [base installation](../getting-started/installation.md). This walkthrough
uses the existing timestamp-preserving module
`eo_network.protocols.example_timestamped`, not a new motor/control interface.
The [codec API](../reference/codec-api.md) defines construction/thread/return-value
rules; [protocols](../reference/protocols.md) defines the default packets.
Run serially with no other consumers/console/rig on default ports.

Use a new **disposable source copy** so the main config stays unchanged. From
your normal source root:

```shell
python examples/codec_fixture.py prepare outputs/codec_fixture_NEW
cd outputs/codec_fixture_NEW
python -m venv .venv
# Activate the fixture's own environment instead of the main one:
# Ubuntu: source .venv/bin/activate    Windows: .venv\Scripts\Activate.ps1
python -m pip install -e .
python scripts/configure.py --webots-home /usr/local/webots
python scripts/build.py
python scripts/configure.py --check
```

Use your actual Webots home if different (for example `C:\Program Files\Webots`
on Windows). The fixture starts without .venv,
native build, generated assets or runtime receipt and owns its own setup.
It copies local source customizations without Git; it is **not an exporter** and
does not relax reviewed-source distribution policy. It records an exact backup
and hash in its ignored .local/codec_tutorial. Keep all next terminals' CWD in
this fixture and use its `python`.

The helper changes exactly these two selections in its config/network.yaml:

```yaml
network:
  protocol: "eo_network.protocols.example_timestamped:TimestampedLrfProtocol"
  command_protocol: "eo_network.protocols.example_timestamped:RateCommandProtocol"
```

All endpoints, RTP/EOM2/OP1 selections and safety parameters stay unchanged.
The LRF encoder overrides only `kind=='lrf'` and explicitly calls
`super().encode(record)` for every other stream. It sends one 30-byte message
`<4sBQQdB`: ELRF magic, version 1, uint64 original seq, uint64 original capture
simulation ns, float64 range metres, uint8 flag (0/1), little-endian. Offsets are
0,4,5,13,21,29. `decode_lrf` returns LrfPacket; false+infinity is representable.
No checksum is provided by this example; EOT1 has CRC32. Use its paired decoder:
`TimestampedLrfProtocol.decode(datagram, "lrf_range")` returns the same
TelemetryRecord and delegates every other channel to EOT1, so a client that loads
network.protocol (the operator station does) reads ELRF with no client edit.
A codec that changes a message in `encode` must change it in `decode` too.

ERAT command is 29 bytes `<4sBQdd`: ERAT magic at 0, version 1 at 4, uint64 seq
at 5, float64 pan/tilt rad/s at 13/21, little-endian. `encode_rate_command` pairs
with `RateCommandProtocol.decode`, which returns MOVE with original seq/rates.
It is MOVE-only; EOT1 STOP/CENTER/FOV are **not** fallback command formats.
Structural length/magic/version are checked; NaN/unsafe rates pass through to
the unchanged semantic refusal boundary. OP1 STOP stays independently available.
Use --tracker-input rates so ERAT reaches that adapter.

First verify actual encoder/decoder peers, three full cameras and unchanged
non-LRF formats. Terminal A in fixture:

```shell
python examples/receive_streams.py --lrf-codec elrf --output outputs/custom_receive_NEW
```

Wait READY, Terminal B:

```shell
python scripts/run_example.py single_drone --tracker-input rates --headless --quit --duration 8 --output outputs/custom_stream_rig_NEW
```

Expect every receiver check true: 200 complete/matched frames per camera, exact
cadence/sequences for ELRF and all seven unchanged EOT1 streams, zero decode/loss
errors. Wrong decoder magic/refusals or unmatched metadata refute substitution.
Unit tests additionally verify fallback bytes equal EOT1 byte for byte.

After both exit, run live custom-command safety. Terminal A:

```shell
python examples/control_client.py --mode custom-rates --output outputs/custom_control_NEW
```

Wait READY, Terminal B:

```shell
python scripts/run_example.py single_drone --tracker-input rates --headless --quit --duration 15 --output outputs/custom_control_rig_NEW
```

Expected every control check true: Manual ignores, explicit Tracker applies
ERAT, replay/99/NaN/malformed are refused, command loss decays, OP1 STOP barriers
fresh input, explicit resume works and final Manual/tower/wheels are zero.
ERAT has no EOT1 STOP phase; it uses independent OP1 STOP. Inspect control.json,
operator_summary.json and network_summary.txt; injected malformed diagnostics are
expected, queue/sender drops/errors are not. This proves real custom peers and
retained safety, beyond a codec-only round trip. Interrupted runs stay failed
evidence; client cleanup sends OP1 STOP and hard loss still decays.

Stop both fixture processes before restoring. From fixture root:

```shell
python examples/codec_fixture.py restore .
python examples/receive_streams.py --lrf-codec eot1 --output outputs/restored_receive_NEW
```

In another fixture terminal run the eight-second rig again with a fresh output;
expect all counts/matches/decoders true using **EOT1** LRF. Then run control_client
--mode rates and a 15 s rate rig again with fresh names; expect default EOT1 MOVE/
STOP plus independent OP1 STOP to pass. Restore verifies the backup checksum and
copies exact original bytes; no main source config was changed. Exit the fixture
terminals (or cd back to the original source) when done. Keep outputs/failed trials
until reviewed; do not delete a fixture while any of its processes is running.

For your own codec add an installed src/eo_* module with __init__.py, refresh
`pip install -e .`, select module:Class and implement both external peers. Repeat
these socket/default-fallback/safety/restoration steps. Never infer a correct
custom command from a successful send alone, or change limits to make it apply.
