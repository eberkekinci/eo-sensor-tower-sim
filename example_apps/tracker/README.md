# Optional OpenCV tracker example

This optional client uses OpenCV CSRT/KCF to track an object you select. It
receives all three RTP streams continuously and displays one camera at a time.
It does not use ground truth or select targets automatically. By default it
sends EOM2 measurements to the shared `eo_tracking` controller. You can also
select the legacy direct-rate mode. The packaged app keeps its existing
appearance algorithm, gains, controls and UI behavior.

From the checkout, complete [installation](../../docs/getting-started/installation.md), including
the native bridge build, then install the optional extra into the same `.venv`:

```bash
.venv/bin/python -m pip install -e '.[tracker]'
.venv/bin/python -m pip check
.venv/bin/python scripts/preflight.py tracker
```

The extra reads the existing OpenCV-contrib pin from `requirements.txt` in this
directory. Common pins stay in the root requirements file. A working desktop
graphics stack is required; do not install a competing headless OpenCV package.
No PYTHONPATH or manual environment exports are needed.

Use the source root in each terminal. Follow [first run](../../docs/getting-started/first-run.md)
for duration, outputs and simulator/console lifetime. Run one simulator at a time:

```bash
# Terminal 1
.venv/bin/python scripts/run_example.py single_drone --tracker-input measurements
# Terminal 2
.venv/bin/python scripts/run_example_tracker.py
# Optional terminal 3: independent authority/status and STOP
.venv/bin/python scripts/manual_console.py
```

The tracker window retains its `EO Tracker 10.5A` title and single-camera layout.
1/2/3 selects a camera, +/− changes the centered acquisition-box size, Space
acquires that box, L switches CSRT/KCF, G toggles gyro, X clears tracking, and
Q/Esc exits. Place the intended object inside the box using manual-console
nudges before acquiring. Camera/box/algorithm changes clear the current track.
The gyro indicator shows ON/OFF; the measurement app takes its initial gyro
setting from `config/tracking_control.json`. Manual-console zoom changes Camera
1/2 actual FOV metadata; tracker +/− changes the box, not the lens.

Fresh valid measurements normally acquire Tracker authority automatically.
Clear, loss and stale selected video/metadata invalidate tracking; the simulator
handles authority and timeout/decay. Explicit manual barriers may require T in
the console before tracking can resume. X in the tracker clears its acquisition;
Space in the **manual console** is the independent all-stop barrier. Exit the
tracker with Q, then request STOP in the console and stop the simulator launcher
with Ctrl+C. A tracker restart reconnects to the same live stream with a new
restart-safe packet sequence, without restarting Webots. Do not run a second
receiver on the same video, metadata or payload-IMU ports.

`--config PATH`, `--tracker csrt|kcf`, `--timing-profile PROFILE`, `--output NEW_DIR`
and `--input-mode measurements|rates` are ordinary launcher arguments. Use the
same timing profile as the simulator. `baseline_25fps` remains default;
`camera_50fps` remains EXPERIMENTAL and is not long-run supported.
`--output` refuses existing directories. Defaults create unique `outputs/` runs.
Each run records its effective config, actual OpenCV/app/interface identities
and selected mode in `run.json`. Measurements produce `measurement_summary.json`;
the rates app produces event and calibration CSV files. The app keeps its
historical interface identifiers; each new run produces its own results.

For the legacy rates app, start the simulator with `--tracker-input rates`,
start the tracker with `--input-mode rates`, and select T in the manual console
to grant Tracker authority. The legacy app also retains WASD gimbal pulses and
C centering, using its existing rates and gains. It supports the baseline GUI path.
Do not send rates to a measurement-configured simulator or interpret rate mode
as an authority grant.

For an unscored measurement smoke, pass `--headless-seconds 8`, optionally
`--headless-idle` to avoid acquiring a box. This mode still initializes
OpenCV's window machinery, so use a working display or Xvfb. It checks transport
and measurements, not intended target identity or GUI acceptance.

`session13_app.py` is the measurement loop; `app.py` retains legacy rates.
`opencv_tracker.py` handles appearance processing, `ui.py` draws the window,
`video_receiver.py` uses the GIL-releasing native bridge, metadata reception
matches camera/RTP timestamps, and `imu_receiver.py` keeps bounded gyro history.
`config.py` checks endpoints against the root network config. Reuse these seams
to build your own client; shared measurement projection/PID/feedforward, offsets
and authority remain in `src/eo_tracking/`. The examples use the default EOT1/EOM2
interfaces; custom codecs need a corresponding client adapter.

Run `.venv/bin/python -m unittest discover -s tests -p 'test_tracker_*.py' -v`
after installing the extra. Without it the OpenCV/UI tests explicitly skip;
skips do not certify tracker operation. See the [interface contract](../../docs/interface_contract.md),
[tracking reference](../../docs/reference/tracking-control.md), [integration](../../docs/tracker_integration.md)
and [app overview](../README.md) for extension boundaries and ports.

The maintainer smoke `.venv/bin/python tools/validation/check_example_tracker.py
--output outputs/tracker_check_NEW` runs two real clients in sequence against one
owned simulator and verifies accepted measurements, restart, invalidation and a
safe final state. It refuses an existing output; it is not a visual or long
pacing gate.

Follow the complete [tracker walkthrough](../../docs/tutorials/example-tracker.md)
for operation, clear/loss, zoom/gyro context, STOP, restart and diagnostics.
The existing metadata app indexes sidecars by configured camera and RTP timestamp;
native video reception validates SSRC/PT. New independent clients should also
validate the sidecar SSRC/PT/geometry, as the [focused receiver](../../examples/receive_streams.py)
does. Use it as a reference when writing your own receiver adapter.
