# Send direct joint rates

Finish [base installation](../getting-started/installation.md), then open both
terminals at the source directory and use its `.venv/bin/python`. This example
sends joint-rate requests directly, bypassing the measurement PID. Authority,
input validation, timeout/decay, limits and physical motors still apply. OpenCV
is not needed. The client receives gimbal state on 5714 and sends OP1 and tracker
requests. Close any monitor, console or tracker you started, and leave other
people's processes running.

Terminal 1:

```bash
.venv/bin/python examples/control_client.py --mode rates --output outputs/rate_client_NEW
```

After READY, Terminal 2:

```bash
.venv/bin/python scripts/run_example.py single_drone --tracker-input rates --headless --quit --duration 15 --output outputs/rate_rig_NEW
```

Expected client exit 0, all checks true in control.json. Initially fresh rates
under Manual are validated/ignored and commanded rates remain zero. At relative
1 s OP1 MODE TRACKER explicitly grants authority. At 1.5–3 s MOVE requests pan
+0.10 rad/s, tilt +0.04 rad/s (head left/down). At 3–4.5 s identical replay,
99 rad/s, NaN and malformed datagrams are refused. Without fresh MOVE the command
ages, enters timeout_decay after 0.2 s and reaches zero after another 0.1 s.
Fresh rates resume at 4.5 s. At 5.4 s EOT1 STOP zeros tower demands; it retains
Tracker mode. OP1 STOP at 6 s returns Manual and blocks fresh movement sent
6.3–7 s. Explicit Tracker at 7.2 s allows the next fresh rates; final OP1 STOP
at 9 s leaves Manual, zero tower demands and zero wheels by completion at 10 s.

Continued commanded motion under Manual or after STOP, no decay state, or
nonzero final wheels means the test failed. Client control.json records states and events;
rig operator_summary.json should show valid/applied/ignored counts and rejected≥4
(replay, unsafe/nonfinite and manual replay), final Manual and zero wheels.
Malformed framing is counted in network_summary.txt. OP1 warning/status and
actual gimbal feedback complement these counters; decode success is not authority.
The source EOT1 timestamp is ignored for freshness, so this protocol cannot prove
that a first-seen network-delayed command is old. Use bounded sender leases,
monotonic sequence and no replay/backlog. See [exact EOT1 semantics](../reference/protocols.md#direct-commands).

To inspect visibly, use client --slow, rig --duration 45 --quit without --headless
and fresh names. Predict gentle left/down motion during active phases, settling
after silence and STOP, no motion during Manual barrier, then explicit resume
and final stop. A position jump or commanded motion through the barrier
indicates a problem.

For ordinary interactive integration after this finite demo, start a new rate
rig and a manual console in separate terminals, press T, wait for Tracker status,
then use a third terminal (the CLI does not select authority):

```bash
.venv/bin/python scripts/eo_net_command_client.py move --pan 0.10 --tilt 0.04 --duration 1
.venv/bin/python scripts/eo_net_command_client.py fov --camera 1 --degrees 60
.venv/bin/python scripts/eo_net_command_client.py center
.venv/bin/python scripts/eo_net_command_client.py stop
```

Wait for input-loss decay after MOVE; FOV slews to the allowed preset. Center
uses the shortest forward heading. All three video streams continue. Finish
with **Space STOP in the manual console**, then Q, then Ctrl+C in the owned
launcher (or its finite quit). The CLI persists sequence in /tmp per checkout
name: --reset-sequence is safe only after rig restart. Coordinate one tracker
writer; don't alternate independent writers with incompatible seq counters.
No configuration changes need restore. To use EOM2 later restart with
--tracker-input measurements and follow its [separate tutorial](measurement-control.md).
