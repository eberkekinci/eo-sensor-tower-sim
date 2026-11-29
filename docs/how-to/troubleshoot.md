# Troubleshooting

From the source root use `python scripts/preflight.py OPERATION`: setup,
build, check, run NAME, manual or tracker. See [installation](../getting-started/installation.md)
and [first run/recovery](../getting-started/first-run.md). The launchers repeat their
checks before creating a scene/app; port checks are snapshots.

**Missing/wrong editable environment or Python dependency.** Create `.venv` with
the same Python major/minor as Webots controllers (tested 3.12), then run
`python -m pip install -e .` and `-m pip check`. Do not share an editable
environment between source trees. Renaming a damaged environment preserves it
while you recreate one. Commands report the required dependency/version or
checkout; do not add PYTHONPATH to hide the failure.

**Controller Python differs from .venv.** Check Webots Preferences → General →
Python command (default `python3` on Ubuntu, `python` on Windows). Correct it or
recreate `.venv` with a matching interpreter. Run preflight checks that setting
before opening a scene.

**Missing native compiler/tools.** `preflight.py build` requires CMake 3.20+ and
ctest everywhere. On Ubuntu it also requires make and a working C++20 compiler:
install cmake g++ make. On Windows it requires a Visual Studio 2022 or newer C++
toolset: install Build Tools or an IDE edition with the *Desktop development with C++* workload, and CMake
(`winget install Kitware.CMake`).

**`python` not found or the wrong interpreter.** Activate this checkout's
environment first (`source .venv/bin/activate` on Ubuntu,
`.venv\Scripts\Activate.ps1` on Windows), or call `.venv/bin/python` /
`.venv\Scripts\python` directly. On Windows, a bare `python3` may open the
Microsoft Store instead of an interpreter.

**Native library for another system.** The bridge is
`build/eo_net_bridge/eo_net_bridge.dll` on Windows and `libeo_net_bridge.so` on
Ubuntu. A `.so` cannot load on Windows. Remove any explicit `library_path` that
names another system's file and rerun `python scripts/build.py`.

**Archive tests ask for Git / local world rejected for export.** Use the normal
`-m unittest discover -s tests -v` workflow. Git and the release allowlist belong
to [source export](../contributing/source-packaging.md). A new local world needs a contribution
review before it can be distributed, so export rejects it until then.

**Tracker extra missing or competing OpenCV.** Install the same source with
`python -m pip install -e ".[tracker]"`, then `preflight.py tracker`. Prefer the copyable command in
[installation](../getting-started/installation.md). It checks CSRT/KCF and receiver
ports before creating app outputs. On Ubuntu a desktop display (or Xvfb) is
needed even for the existing headless-seconds smoke. Do not run another tracker/monitor on the same
video, metadata or payload-IMU ports.


**Wrong or missing Webots build.** Use an official R2025a build containing the
configured minimum commit or a descendant. On Ubuntu the system command must
resolve to the selected home; on Windows the home must contain
`msys64\ucrt64\bin\webots.exe` (`msys64\mingw64\bin` in older builds). Its installed identity must match the version
output. Rerun `python scripts/configure.py --webots-home HOME` (for example
`/usr/local/webots` or `C:\Program Files\Webots`) after changing an
installation. See [runtime setup](../getting-started/runtime-compatibility.md).

**Ancestry metadata unavailable or stale.** First-time verification of a later
build needs upstream metadata or `--webots-source /path/to/webots-source-checkout`
containing both commits. Retry setup after a network/rate-limit error. Once
configured, runtime-identity checks are offline; scene assets must also be
cached for an offline launch. A changed binary or minimum needs
fresh setup; a newer date alone is not proof of compatibility.

**Generated Mavic missing.** Run `python scripts/configure.py`. On the first
installation it may need network access to fetch the checksum-pinned Webots
asset. A digest mismatch is fatal.

**Missing ground, falling vehicle, absent nodes or asset preflight failure.** Run
`python scripts/check_world_assets.py worlds/single_drone.wbt --no-network`
with the affected world path. Read each missing dependency and its consequence.
A missing stock Floor can remove collision ground. See [asset checks](check-world-assets.md)
for connected/offline recovery and the checker's limits. Inspect Webots/controller
logs even after a passing availability check.

**Native bridge missing.** From the source root run `python scripts/build.py`.
Inspect CMake/compiler diagnostics; do not select the pure-Python backend for
video because it intentionally refuses RFC 4175 video.

**SUMO or traffic tools missing.** The `moving_cars` example requires SUMO
(tested with 1.18.0). On Ubuntu install `sudo apt install sumo sumo-tools`; on
Windows use the official SUMO installer, which sets `SUMO_HOME` (the launcher
also finds `sumo.exe` there when it is not on `PATH`). Then rerun the example. The launcher
checks the commands, Python tools and matching installed Webots `city_net`
files and sets up its child environment automatically.

**Input or receiver port already in use.** The launcher refuses to take the port. Close only
a process you own or change the endpoint configuration for both sides.

**No telemetry in the monitor.** Start the monitor before the simulator, confirm
host/ports and `enabled` flags, and keep both processes on the same selected
codec. EOT1 monitor cannot decode a custom layout.

**Commands are refused.** Confirm monotonic sender sequence, finite/range-safe
values, camera ID, and packet codec. The tracker port accepts EOM2 measurements
plus EOT1 FOV only; EOT1 MOVE, CENTER and STOP are always refused as
`wrong_profile`, because trackers never command motor rates.

**Motion stops after input ends.** This is the required timeout/decay fail-safe.
Send fresh commands/measurements at a rate comfortably inside the configured
timeout.

**Rates look irregular from packet arrivals.** Use embedded simulation time and
sequence for authoritative cadence. The supported paced baseline now uses the
paced emitter and final sender spacing; Linux kernel-timestamped loopback
arrival checks passed. Kernel timestamps exist only on Linux: on Windows the
monitor records user-space arrival times, which are non-certifying. Application receive-loop timestamps can still bunch if
the receiver thread is delayed. See [paced output](../concepts/time-and-paced-output.md).

**50 fps warning or pacing failure.** `camera_50fps` is experimental. Do not
relax limits, lower fidelity, or report it as supported. Use the default profile.
