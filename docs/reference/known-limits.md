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

The runtime is the official Webots R2027a release; setup and launches need no
network. See [runtime setup](../getting-started/runtime-compatibility.md). Most
timing, pacing and tracking measurements quoted in these docs were made on
Webots R2025a (minimum commit `177f893`). A comparison on R2027a (2026-12-20)
found bit-identical physics and control traces, pacing within the R2025a
run-to-run spread and slightly higher city capacity (1.52× against 1.49×); the
30-minute city gates were not repeated. Camera images are darker on R2027a: its
PBR lighting fix makes lit surfaces 11–19 % darker (the sky is unchanged), so
pixel values and image statistics differ from R2025a recordings.

The measured reference platform is Ubuntu 24.04 x86-64 / Python 3.12. Those
measurements are not results for every binary/GPU/workstation. Run affected local
checks after changing installations. Loopback results do not certify an external
network's spacing or an external tracker. Use embedded timestamps and sequences.

### Windows

Windows 10/11 x64 is supported with the same Python commands as Ubuntu; there
are no per-platform scripts. Its current limits:

- **Webots runtime partly verified.** The native build (MSVC), CTest suites and
  Python tests run in Windows CI. A second CI workflow (`webots-windows.yml`)
  installs the R2027a release silently (all users, `C:\Program Files\Webots`)
  and passes setup, the offline `--check` and the world-asset check; it runs when
  setup-related files change or by hand. No world has been launched on Windows
  with R2027a (the CI runners have no GPU). The checks below were made on R2025a.
  On a workstation with an installed R2025a
  nightly (per-user install, UCRT64 layout `msys64\ucrt64\bin\webots.exe`),
  setup, preflight and paced 120-second `single_drone` and `multi_drone` runs
  (`--quit`) passed: controllers started and stopped cleanly, the run log was
  captured, exact stream counts were delivered, and `examples/receive_streams.py`
  rebuilt every frame without loss. The `moving_cars` city ran with SUMO 1.28.0
  and shut down cleanly, but could not keep real time on that workstation (see
  below). The Python preference registry location and the
  `%LOCALAPPDATA%\Cyberbotics\Webots\cache\assets` cache path also matched.
  The manual console (including Shift+arrow nudges) and the example tracker
  also worked interactively on `multi_drone`. Ctrl+C shutdown is not yet
  verified on Windows. A nightly Webots CI job will verify these paths.
- **City capacity on older hardware.** On a 2017-era Windows PC (Ryzen 5 2600,
  GTX 1060 6 GB), headless unpaced capacity was 1.84× real time for
  `multi_drone` but 0.83× for `moving_cars` (camera-render steps 22 ms, other
  steps 6.4 ms). Paced city runs there invalidate within about one simulation
  second and continue unpaced. The limit was Webots' main thread on the CPU
  (about 92% of one core) while the GPU was about 15% busy, so single-core CPU
  speed matters more than the graphics card. Measure capacity before relying on
  paced city runs on other hardware.
- **Example tracker CSRT cost on older hardware.** On the same PC, the packaged
  tracker's CSRT update took about 36 ms per 640×512 frame with its default
  single OpenCV thread and 96 px box, nearly the whole 40 ms camera period.
  Live measurement age reached 120–136 ms, close to the 160 ms limit. KCF took
  about 3 ms and stayed one frame old. Press L or pass `--tracker kcf` on such
  hardware; KCF is the tracker's existing alternative algorithm.
- **Occasional Webots stall about 14 s into GUI runs (cause unknown).** Two of
  four paced GUI runs showed a Webots main-thread stall at 13.9–14.0 s of
  simulation time: 252 ms, which invalidated that run, and 30 ms. Controller
  work stayed below 1 ms throughout. Candidates are window interaction (moving
  or resizing a window suspends the application's event loop on Windows) and
  Webots' own startup HTTPS requests (update check, telemetry), which logged a
  `QSslSocket` warning in GUI runs but not in a headless run. Leave the Webots
  window alone during timing runs.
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
- **Manual console.** The console reads Win32 key events, so Shift+arrows
  reach the fast tier as on Ubuntu (`msvcrt` would drop the modifier).
  Upper-case I/J/K/L also work. Esc stops, as on Ubuntu. In the tracker window
  Esc and Q quit the tracker instead, so keep STOP in the console window.

## City traffic and pedestrians

The default city scene caps active SUMO cars at ten, retains five stock model
types, six animated pedestrians, buildings and an airborne reference. Thirty-
and fifteen-active-car variants failed pacing on the tested workstation;
increasing density invalidates the current evidence.

Pedestrians and SUMO traffic do not coordinate yielding. Brief pedestrian–car
overlap is a known scenario limitation. This scene is an integration fixture,
not an autonomous-driving or pedestrian-safety model. Stock assets keep their
individual [license notices](asset-provenance.md).

## Data and validation boundaries

- Frame timestamps/sequences preserve capture identity, but metadata FOV is read
  from active optics on the sender worker after video send. Slew/backlog can
  make it newer than capture. See [metadata semantics](protocols.md#video-and-matched-frame-metadata).
- Some configuration values are declarations or need world/PROTO mirrors rather
  than live YAML application. The vehicle-IMU YAML mount is flattened to vehicle
  coordinates; its PROTO wrapper is tower-local. Use the complete
  [ownership/mirror reference](configuration.md).
- Scripted target truth is the analytic commanded pose, while vehicle/head/city
  poses have Supervisor readbacks. Readbacks/images can precede that step's
  command. slant_range is origin-based. [Truth meanings](../tutorials/create-a-world.md#truth-fields)
  do not define tracking-error reporting; the offline [tracking analyser](../how-to/debug-tracking.md)
  applies the measured [truth timing rule](tracking-debug.md#truth-timing-rule).
- Webots process exit 0 does not prove each controller succeeded. Require logs,
  completed duration, complete streams and healthy summaries. After a short
  pacing interruption the run re-anchors and keeps streaming, but it stays
  invalidated; keep that numerical failure separate from a successful visual
  inspection. [Run checks](../how-to/validate-and-record-a-run.md) explain the evidence.
- Local clone/archive setup reuses the workstation's installed runtime, graphics
  and stock cache. It does not establish the separate graphics-host
  [public-docs walkthrough](../contributing/release-validation.md#independent-public-docs-walkthrough)
  or certify another network/build/host.

## Model and integration scope

The tower is physically plausible, not validated against production hardware.
Scripted aircraft motion does not model flight control, and the propeller
animation does not represent physical RPM. Long-range objects encounter pixel-resolution limits.
An optional existing OpenCV client is packaged under `example_apps/tracker`;
no automatic target selection or camera handover is bundled.
Layouts with several, stacked or riding towers have their own limits (three
cameras in total, no compensation of a carrying tower's motion, no base or mast
mass); see [use two towers](../how-to/use-two-towers.md#limits).

The legacy `example_compact` codec intentionally omits timestamps and camera
metadata and wraps its counter at 16 bits. It demonstrates wire-layout freedom;
its consumers cannot reconstruct authoritative sample time. Use default EOT1
or the timestamp-preserving examples for measured timing. See [custom codecs](../how-to/custom-codecs.md).
