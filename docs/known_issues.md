# Known limits

## HIGH-RATE-001: experimental 50 fps

`baseline_25fps` remains supported and default. The opt-in 4 ms / 50 fps profile
passed short and ten-minute pacing checks but failed its required 30-minute
gate: maximum lateness 58.802 ms and 51 releases beyond the 40 ms limit.
It retained exact cadence and 90,000 complete frames per camera without packet
loss or queue/consumer errors. The failed evidence remains in the local archive.

Do not classify this profile as supported until affected sensor, control,
transport, long pacing and visual checks pass against unchanged limits. The
baseline's paced-output evidence does not establish high-rate timing support.

## Runtime and platforms

The compatibility floor is Webots R2025a commit
`177f893596c338bec88095ecf6c513e3847b19f1`, inclusive of descendants. An
exact historical installer is not required. First-time ancestry verification of
a later build needs public upstream metadata or a local source checkout; cached
checks and launches are offline. See [runtime setup](runtime.md).

The measured reference platform is Ubuntu 24.04 x86-64 / Python 3.12 and the
recorded validated build. Newer eligible builds are expected to work, but those
measurements are not results for every binary/GPU/workstation. Run affected local
checks after changing installations. Loopback results do not certify an external
network's spacing or an external tracker. Use embedded timestamps and sequences.

### Windows

Windows 10/11 x64 is supported with the same Python commands as Ubuntu; there
are no per-platform scripts. Its current limits:

- **Webots runtime unverified.** The native build (MSVC), CTest suites and
  Python tests run in Windows CI. Locating, launching and stopping Webots has not
  yet been verified against a real Windows installation, and neither have
  controllers, the SUMO city or the asset cache path. That covers
  `msys64\mingw64\bin\webots.exe`, the Python preference read from the
  registry, and the `%LOCALAPPDATA%\Cyberbotics\Webots\cache\assets` cache.
  A nightly Webots CI job will verify these paths.
- **Timing evidence is non-certifying.** The wire-arrival acceptance gate needs
  Linux `SO_TIMESTAMPNS` kernel receive timestamps, so `eo_net_monitor.py`
  refuses `--kernel-timestamps` on Windows and records user-space arrival times
  instead. Certify pacing on Ubuntu.
- **Timer resolution.** Pacing uses QueryPerformanceCounter (Python 3.12's
  Windows `time.monotonic` ticks only every ~15.6 ms). Webots controllers, the
  monitor and the tracker also request a 1 ms system timer with
  `timeBeginPeriod(1)`. Windows 11 may still throttle a process whose window is
  minimized or hidden.
- **Stopping a run.** Ctrl+C sends CTRL_BREAK to the simulator's process group.
  If Webots does not exit within 15 seconds, the launcher ends its whole process
  tree so controllers are not left running.
- **Manual console.** Windows reports no modifiers on arrow keys; reach the
  Shift tier through upper-case I/J/K/L. Esc stops, as on Ubuntu.

## City traffic and pedestrians

The default city scene caps active SUMO cars at ten, retains five stock model
types, six animated pedestrians, buildings and an airborne reference. Thirty-
and fifteen-active-car variants failed pacing on the tested workstation;
increasing density invalidates the current evidence.

Pedestrians and SUMO traffic do not coordinate yielding. Brief pedestrian–car
overlap is a known scenario limitation. This scene is an integration fixture,
not an autonomous-driving or pedestrian-safety model. Stock assets keep their
individual [license notices](asset_provenance.md).

## Data and validation boundaries

- Frame timestamps/sequences preserve capture identity, but metadata FOV is read
  from active optics on the sender worker after video send. Slew/backlog can
  make it newer than capture. See [metadata semantics](reference/protocols.md#video-and-matched-frame-metadata).
- Some configuration values are declarations or need world/PROTO mirrors rather
  than live YAML application. The vehicle-IMU YAML mount is flattened to vehicle
  coordinates; its PROTO wrapper is tower-local. Use the complete
  [ownership/mirror reference](reference/configuration.md).
- Scripted target truth is the analytic commanded pose, while vehicle/head/city
  poses have Supervisor readbacks. Readbacks/images can precede that step's
  command. slant_range is origin-based. [Truth meanings](tutorials/create-a-world.md#truth-fields)
  do not define tracking-error reporting; that feature remains deferred.
- Webots process exit 0 does not prove each controller succeeded. Require logs,
  completed duration, complete streams and healthy summaries. A GUI can continue
  visually after pacing invalidation; keep that numerical failure separate from
  a successful visual inspection. [Run checks](how-to/validate-and-record-a-run.md) explain the evidence.
- Local clone/archive setup reuses the workstation's installed runtime, graphics
  and stock cache. It does not establish the separate graphics-host
  [public-docs walkthrough](contributing/release-validation.md#independent-public-docs-walkthrough)
  or certify another network/build/host.

## Model and integration scope

The tower is physically plausible, not validated against production hardware.
Scripted aircraft motion does not model flight control, and the propeller
animation does not represent physical RPM. Long-range objects encounter pixel-resolution limits.
An optional existing OpenCV client is packaged under `example_apps/tracker`;
no automatic target selection or camera handover is bundled.

The legacy `example_compact` codec intentionally omits timestamps and camera
metadata and wraps its counter at 16 bits. It demonstrates wire-layout freedom;
its consumers cannot reconstruct authoritative sample time. Use default EOT1
or the timestamp-preserving examples for measured timing. See [custom codecs](custom_protocol.md).
