# EO Sensor Tower Simulation

A Webots test rig for external multi-camera trackers. A drivable ground vehicle
carries a physical pan/tilt tower, three simultaneous cameras, separate payload
and vehicle IMUs, a scalar laser rangefinder, and joint feedback. Connect an external
tracker to send target measurements (and zoom requests); the tower closes the
track loop and trackers never command motor rates. An optional OpenCV client
shows how that interface works.

The supported default is **8 ms physics / 25 fps**, with all three cameras at
640 × 512. The opt-in 4 ms / 50 fps profile remains **EXPERIMENTAL** after its
failed 30-minute pacing gate. See [compatibility and limits](docs/reference/known-limits.md).

## Start here

1. [Install a clone or Git-free source archive](docs/getting-started/installation.md).
   Use one checkout-local editable `.venv`; the tracker extra is optional.
   Platforms: Ubuntu 24.04 x86-64 (reference, timing-certified) and Windows 10/11
   x64 (supported; Webots runtime unverified, timing non-certifying), Python 3.12.
   Official Webots R2025a must meet the [inclusive minimum-commit policy](docs/getting-started/runtime-compatibility.md).
   Commands assume the checkout's `.venv` is activated.
2. [Run, operate and safely stop an example](docs/getting-started/first-run.md).
   After installation/configuration/build, use two terminals at the source root:

   ```shell
   # Terminal 1
   python scripts/run_example.py single_drone --duration 60 --quit
   # Terminal 2
   python scripts/manual_console.py
   ```

   Wait for connected status. Arrow keys nudge, C centers, Space stops, Q stops
   and exits the console. The simulator closes separately at 60 simulation seconds.
3. Try [multi_drone or the SUMO city](docs/how-to/select-and-customize-scenes.md), or
   [receive complete frames and telemetry](docs/tutorials/receive-streams.md).
   Run one simulator at a time; no manual environment exports are needed.

## Next tasks

- [Send measurements](docs/tutorials/measurement-control.md) or
  [build a client](docs/tutorials/build-a-control-client.md).
- [Use the example apps](example_apps/README.md), [change configuration](docs/how-to/change-configuration.md),
  or [create a world](docs/tutorials/create-a-world.md).
- [Record/check a run](docs/how-to/validate-and-record-a-run.md),
  [find commands](docs/reference/commands.md), or [troubleshoot](docs/how-to/troubleshoot.md).
- [Documentation index](docs/README.md), [contributing](CONTRIBUTING.md),
  [Unreleased changes](CHANGELOG.md), [local source review](docs/contributing/source-packaging.md).

Source code written for this project, including udp_rtp, is licensed under
Apache-2.0. External assets retain
their [own notices](docs/reference/asset-provenance.md) and are acquired separately. Please
cite Ekin Berk Ekinci, *EO Sensor Tower Simulation*, and identify the source
commit or source archive SHA-256; [CITATION.cff](CITATION.cff) supplies metadata.
Citation is requested, not an extra [license condition](docs/reference/licensing.md).
