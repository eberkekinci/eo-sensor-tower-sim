# Operate the manual example

Finish [installation](../getting-started/installation.md), then open two terminals
at the source directory. Use its `python` in each. The
[manual-control README](../../example_apps/manual_control/README.md) lists all keys.
In Terminal 1:

```shell
python scripts/run_example.py single_drone --duration 120 --quit
```

Terminal 2:

```shell
python scripts/manual_console.py
```

Wait for connected, advancing simulation feedback and actual runtime/world
identity. In Manual, one arrow nudges 0.15° (Shift 1°), then stops renewing when
complete; C centers; Space STOP. WASD gives bounded wheel pulses. Camera 1/2/3
selection and +/- changes lens FOV through the finite-rate actuator. T requests
Tracker and M Manual. In Tracker, arrows adjust persistent image offsets instead
of requesting a manual absolute destination; R resets offsets. Without valid
measurements the offsets persist without causing motion.

Expected: fixed information area, in-place changing status and responsive small
commands and zero commanded motion after STOP. If feedback freezes or commanded
motion continues after STOP, check the run logs. Changes to geometry or visible
controls also need a visual check in Webots.

Status distinguishes commanded/measured rates, metadata freshness, authority,
offsets and warnings. `target_deg` is a transient Manual nudge destination and
usually null during tracking/centering; it is not tracking-error telemetry.
Ground-truth tracking error is not live telemetry; it comes from the offline
[tracking analyser](../how-to/debug-tracking.md). See
[status fields](../reference/protocols.md#op1-manual-requests-and-status).

Q or Ctrl+C sends all-stop and restores the terminal, leaving the rig independent.
Restart the same console command to reconnect while Webots is live. The finite
rig quits at 120 simulation seconds; Q still closes the console afterward. For
early exit Space, Q, then Ctrl+C in the owned simulator launcher. Results are in
the launcher's printed unique output path (operator_summary, queues, network,
webots.log); the console creates no separate evidence log. No config restoration
is needed. A disconnected console → inspect rig log/5800 ownership and restart
only your own processes. [First run](../getting-started/first-run.md) explains
pause/quit/retry semantics.

With more than one tower ([run two towers](../how-to/use-two-towers.md)), each tower has its own OP1
port: block k adds k × 1000, so tower_b's console is
`python scripts/manual_console.py --port 6800`. Only the first tower drives the
wheels.
