# Manual-control example

This external terminal app sends OP1 requests and displays simulator status.
It requires the base installation and an interactive stdin TTY; it has no OpenCV dependency.
Redirecting stdout is supported, but piping stdin is refused.

Complete the base [installation](../../docs/getting-started/installation.md)
once, then follow [first run](../../docs/getting-started/first-run.md) for terminal,
duration/output and recovery details. Use the source root in each terminal.

In terminal 1 start the simulator, then in terminal 2 start the console:

```shell
# Terminal 1
python scripts/run_example.py single_drone
# Terminal 2
python scripts/preflight.py manual
python scripts/manual_console.py
```

`--host` and `--port` take their defaults from `config/operator.json`.
No environment exports are required. In a TTY the information region stays
stationary while status rows update. Redirected output uses bounded state-change
and heartbeat messages. Wait for connected status and the actual world/build
identity before issuing motion.

| Keys | Action |
|---|---|
| Arrows or I/J/K/L; Shift for large | Manual: finite head nudge. Tracker: persistent image offset |
| W/A/S/D; Shift for fast | Bounded vehicle drive/turn pulse |
| 1 / 2 / 3 then + / - | Select Camera 1/2/3 zoom control and slew its FOV |
| C | Center head using the shortest equivalent forward pan heading |
| R | Reset persistent image offset |
| M / T | Explicit Manual / Tracker authority selection |
| Space / Esc / Q | STOP; Q also exits |
| 5 / X | Freeze head / halt vehicle |
| H | Information notice |

A tracker's valid fresh acquisition normally acquires Tracker authority
automatically; clear/loss returns Manual. Explicit manual actions and STOP
form barriers to automatic reacquisition. Under the explicit policy, T selects
Tracker. Status reports authority, offsets, FOV, safety and feedback
freshness. The console never owns the simulator's safety logic.

Press Q or Ctrl+C to request all-stop and restore the terminal. This leaves
Webots running. Stop its launcher with Ctrl+C when finished, or use
`--duration 60 --quit` for a finite run. Command-loss protection applies if the
console disconnects. Simulator evidence is in the launcher's unique output
directory, including `operator/operator_summary.json`, queue/network summaries
and `webots.log`; this app does not create its own run log.

`app.py` maps keys to `eo_operator.protocol.OperatorRequest` and handles status.
`terminal_keys.py` decodes terminal input; `status_display.py` renders status.
Change a client interaction here; change shared authority/safety in `eo_operator`
or `eo_tracking`, not in a UI. Use the [packet contract](../../docs/reference/protocols.md)
to write a replacement console. Validate with
`python -m unittest discover -s tests -p test_manual_console.py -v`
and a live simulator check. See [example apps](../README.md) for process/port ownership.

A copyable [operation/reconnect walkthrough](../../docs/tutorials/operate-the-tower.md)
and the [OP1 status reference](../../docs/reference/protocols.md#op1-manual-requests-and-status)
cover expected responses, output files and failure observations. `target_deg`
is only a temporary Manual nudge destination; it is normally absent during
measurement tracking. Ground-truth tracking-error reporting is deferred.

With more than one tower, point the console at another tower's OP1 port with
`--port` (block k adds k × 1000; tower_b: `--port 6800`). See
[run two towers](../../docs/how-to/use-two-towers.md).
