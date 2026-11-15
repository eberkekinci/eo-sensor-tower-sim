# Walk through the existing OpenCV tracker

Complete [base installation](../getting-started/installation.md), configure and
native build, then install the extra in the **same** `.venv`:

```bash
.venv/bin/python -m pip install -e '.[tracker]'
.venv/bin/python -m pip check
.venv/bin/python scripts/preflight.py tracker
```

Use source root CWD in each terminal. A working desktop/OpenGL/OpenCV window
backend is required; headless smoke still initializes UI machinery, so Xvfb or a
desktop is needed. Do not install a competing OpenCV/headless distribution.
Stop your own monitor/native receiver/previous tracker: this app owns all three
video/metadata ports and payload IMU 5710. Preserve other owners. OP1 console can
coexist and supplies independent STOP. Do not run the finite control demo with it.

```bash
# Terminal 1
.venv/bin/python scripts/run_example.py single_drone --tracker-input measurements --duration 180 --quit
# Terminal 2
.venv/bin/python scripts/manual_console.py
# Terminal 3
.venv/bin/python scripts/run_example_tracker.py --output outputs/tracker_walkthrough_NEW
```

Wait for live selected-camera video and connected console status. Before
inspection, predict: 1/2/3 chooses a live camera, +/- resizes the centered box,
Space acquires only what you place inside it, X clears and returns automatic
authority to Manual, and independent console Space STOP blocks continuing
measurement motion. Blank/frozen video, changed controls or continued commanded
motion after the STOP barrier indicates a problem. These checks describe the
expected controls; recheck them if you change the client or its visible behavior.

Use Manual nudges to put the intended object inside the box, then Space in the
**tracker** to acquire. CSRT/KCF is the existing appearance algorithm, with no
autonomous selection or truth input. L changes algorithm, G toggles gyro (ON/OFF
indicator), X clears; source/box/algorithm changes clear current tracking. Manual
console +/- changes lens FOV; tracker +/- changes box size. Actual intermediate
FOV metadata accompanies zoom. A new camera/FOV/gyro context resets core PID
history; client FF is unavailable across FOV changes/gaps until coverage resumes.

Valid acquisition normally grants Tracker automatically. Manual overrides may
require console T or a fresh clear then acquire. Arrows under Tracker adjust
persistent desired image offsets; R zeros them. Clear/loss returns Manual;
silence expires motion and can leave mode Tracker. Status/age/validity show the
difference. G OFF disables shared gyro compensation and this producer's FF
estimate; missing gyro coverage does not imply valid zero FF. See
[shared control](../reference/tracking-control.md).

Exit tracker with Q/Esc; cleanup sends an invalidation against the last matched
frame (it can be refused if already stale, with timeout still active). Restart
the same command using a **new output name** while rig/console remain active;
packet sequence resumes safely above earlier values on this host, streams
reconnect and acquisition remains explicit. Finish X/Q in tracker, Space/Q in
console, then Ctrl+C in the owned launcher (or its finite quit). Do not press
Play on a completed run; launch fresh outputs for another test.

Tracker output run.json records config, actual OpenCV/app/interface and input
mode; config.yaml is the effective app config; measurement_summary.json counts
measurements, valid FF, invalidations and send_dropped. The measurement app does
not emit the legacy event/calibration CSVs. Rig output records authority/rejected/
expired/projection counters, PID history, queues and sender shutdown. These are
not ground-truth tracking-error metrics or intended-object identity certification.

The optional **legacy rate** path requires a new rig with --tracker-input rates,
tracker --input-mode rates, and explicit console T. It retains its own existing
visual-servo gains, gyro horizon and WASD/C controls. Do not mix its settings or
evidence with the shared EOM2 controller. See the [app code map](../../example_apps/tracker/README.md).

Repeatable nonvisual checks (run serially, with free endpoints):

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_tracker_*.py' -v
.venv/bin/python tools/validation/check_example_tracker.py --output outputs/tracker_restart_NEW
```

The maintainer smoke launches one owned rig and two consecutive real clients,
checks measurement/FF production, accepted inputs, exit invalidation and final
Manual/zero wheels. It acquires a central box for a bounded smoke; it does not
verify which object was acquired or replace looking at the view yourself.
Skipped optional tests do not check tracker operation. Missing cv2 → install the
extra; bind error → inspect endpoint owners; no valid FF → check gyro ON and
simulation coverage, sequence gaps and FOV transitions; unexpected motion →
console STOP before diagnosis. No baseline config/gain change is required.
