# First run and safe shutdown

Complete [installation](installation.md) first. All terminals below must use the
same source root as their working directory and `python` interpreter.
You can also run the commands from another directory using absolute script
paths. A relative `--output` path is resolved from the directory you run it in.

## Terminal 1: simulator

```shell
python scripts/preflight.py run single_drone
python scripts/run_example.py single_drone --duration 60 --quit
```

Expected: preflight reports the actual Webots identity, then the launcher prints
`Outputs: /.../outputs/<unique run>` and opens Webots in fast mode. Wait for
controller initialization and advancing simulation time. All three cameras stream
at 25 fps; `--headless` only suppresses the main 3D view and still needs working
rendering support. The launcher redirects Webots/controller output to that run's
`webots.log`, so a quiet launcher terminal is normal.

You should see one airborne target and the vehicle carrying the tower. The
manual console should show live status, respond to nudges and set commanded
motion to zero after STOP. If status freezes, launch fails or commanded motion
continues after STOP, inspect the run log before continuing.

## Terminal 2: manual console

Open this terminal promptly while the finite run is active:

```shell
python scripts/preflight.py manual
python scripts/manual_console.py
```

Expected: the terminal shows the stable information area and updating connected
status, actual world/build and fresh pan/tilt feedback. A disconnected indicator
can persist during Webots initialization; wait for fresh feedback before motion.
Press an arrow once for a small Manual head nudge, C to center, then Space for
STOP. WASD supplies bounded wheel pulses. The complete control table and authority
behavior are in the [manual app guide](../../example_apps/manual_control/README.md).
No optional tracker is needed for this check.

Press Q in the console to send STOP, exit and restore the terminal. The simulator
continues independently. Restarting the console reconnects to a live run. The
optional [tracker](../../example_apps/tracker/README.md) is another independent
process; it must be the only receiver on its video/metadata/payload-IMU ports.
A telemetry monitor can coexist with the simulator, but cannot share those
receiver ports with the tracker. No general receiver is needed for this first run.

## Duration, pause and quit

`run_example.py` defaults to **1,800 simulation seconds**, then finalizes its
controllers/logs and pauses Webots. Without `--quit` the launcher remains waiting
for the open simulator to close; an open paused window is not a launcher hang.
Do not press Play to turn a completed run into a new run: launch again for fresh
controllers, sequences and outputs.

`--duration 60 --quit` finalizes and closes the owned Webots after 60 simulation
seconds; it does not exit the console or tracker. Exit those separately. Keep
the Webots mode selected by the launcher: fast with project-owned wall pacing.
The default is 8 ms / 25 fps. `camera_50fps` remains EXPERIMENTAL.

For early shutdown, request Space STOP in the manual console, exit the tracker
with Q if running, then Q in the console. In Terminal 1 press Ctrl+C to close
that launcher's owned Webots process group. Closing the owned Webots GUI also
releases the waiting launcher. An interrupted run may have partial summaries;
it is not a completed numerical validation run. Input loss still invokes the
simulator's timeout/decay safety. Never kill a process by name or by port number.

## Locate results, retry and clean up

Every default launch creates a new ignored directory under `outputs/`, printed
before Webots starts. `--output outputs/my_first_run` selects a **new** directory;
existing paths are refused. Reuse its name only by choosing a new suffix, not by
overwriting evidence. Important files in that directory are:

| File | What it tells you |
|---|---|
| `run.json` | Actual Webots build/compatibility, command, profile, duration and traffic identity |
| `webots.log` | Startup, controller messages, warnings/errors and completion |
| `scene_summary.txt` | Completed simulation duration, scenario and wall pacing summary |
| `operator/operator_summary.json` | Authority/control counters and final state |
| `operator/queue_stats.csv` | Bounded queue counts, depths, drops and consumer errors |
| `operator/network_summary.txt` | Sender/emitter counts, errors and clean thread shutdown |

A useful completed run has the requested final simulation time, no unexplained
warnings/errors, bounded queues without drops/errors, active emitter and clean
shutdown. The [validation guide](../contributing/validation.md) describes packet, cadence and
safety measurements; a visible image alone does not establish those results.
Ground-truth tracking-error reporting is not part of this workflow; see
[debug tracking](../how-to/debug-tracking.md).
Follow [record/check a run](../how-to/validate-and-record-a-run.md) for a copyable
receiver/truth check and [command reference](../reference/commands.md) for options.

Prerequisite failures should appear before a scene/output is created. If Webots
itself fails, retain the printed run directory, read `webots.log`, and rerun
`preflight.py run NAME` after repair. Close only a conflicting process you own;
otherwise coordinate with the person running it or change both endpoint configurations.
TraCI may take a few seconds to release after city shutdown. Temporary launch
worlds are removed by the launcher on exit. A crash can leave ignored hidden
world files; preserve the failed run, verify no owned launch remains, and inspect
those files before removing them. Normal outputs are intentionally retained;
remove only run directories you have reviewed and no longer need. A damaged
`.venv` can be renamed for preservation, then recreated using installation steps.

After stopping the first example, try `multi_drone` with the same launch command,
or `moving_cars` after its optional SUMO preflight. Run one simulator at a time.
