# Troubleshooting

From the source root use `.venv/bin/python scripts/preflight.py OPERATION`: setup,
build, check, run NAME, manual or tracker. See [installation](getting-started/installation.md)
and [first run/recovery](getting-started/first-run.md). The launchers repeat their
checks before creating a scene/app; port checks are snapshots.

**Missing/wrong editable environment or Python dependency.** Create `.venv` with
the same Python major/minor as Webots controllers (tested 3.12), then run
`.venv/bin/python -m pip install -e .` and `-m pip check`. Do not share an editable
environment between source trees. Renaming a damaged environment preserves it
while you recreate one. Commands report the required dependency/version or
checkout; do not add PYTHONPATH to hide the failure.

**Controller Python differs from .venv.** Check Webots Preferences → General →
Python command (default python3). Correct it or recreate `.venv` with a matching
interpreter. Run preflight checks that setting before opening a scene.

**Missing native compiler/tools.** `preflight.py build` requires CMake 3.20+,
ctest, make and a working C++20 compiler. On Ubuntu install cmake g++ make.

**Archive tests ask for Git / local world rejected for export.** Use the normal
`-m unittest discover -s tests -v` workflow. Git and the release allowlist belong
to [source export](release_manifest.md). A new local world needs a contribution
review before it can be distributed, so export rejects it until then.

**Tracker extra missing or competing OpenCV.** Install the same source with
`.venv/bin/python -m pip install -e '.[tracker]'`, then `preflight.py tracker`. Prefer the copyable command in
[installation](getting-started/installation.md). It checks CSRT/KCF and receiver
ports before creating app outputs. A desktop display is needed even for the
existing headless-seconds smoke. Do not run another tracker/monitor on the same
video, metadata or payload-IMU ports.


**Wrong or missing Webots build.** Use an official R2025a build containing the
configured minimum commit or a descendant. The system command must resolve to
the selected home and its installed identity must match the version output.
Rerun `.venv/bin/python scripts/configure.py --webots-home /usr/local/webots` after changing
an installation. See [runtime setup](runtime.md).

**Ancestry metadata unavailable or stale.** First-time verification of a later
build needs upstream metadata or `--webots-source /path/to/webots-source-checkout`
containing both commits. Retry setup after a network/rate-limit error. Once
configured, runtime-identity checks are offline; scene assets must also be
cached for an offline launch. A changed binary or minimum needs
fresh setup; a newer date alone is not proof of compatibility.

**Generated Mavic missing.** Run `.venv/bin/python scripts/configure.py`. On the first
installation it may need network access to fetch the checksum-pinned Webots
asset. A digest mismatch is fatal.

**Missing ground, falling vehicle, absent nodes or asset preflight failure.** Run
`.venv/bin/python scripts/check_world_assets.py worlds/single_drone.wbt --no-network`
with the affected world path. Read each missing dependency and its consequence.
A missing stock Floor can remove collision ground. See [asset checks](how-to/check-world-assets.md)
for connected/offline recovery and the checker's limits. Inspect Webots/controller
logs even after a passing availability check.

**Native bridge missing.** From the source root run `.venv/bin/python scripts/build.py`.
Inspect CMake/compiler diagnostics; do not select the pure-Python backend for
video because it intentionally refuses RFC 4175 video.

**SUMO or traffic tools missing.** The `moving_cars` example requires the
Ubuntu `sumo` and `sumo-tools` packages (tested with SUMO 1.18.0). Install them
with `sudo apt install sumo sumo-tools`, then rerun the example. The launcher
checks the commands, Python tools and matching installed Webots `city_net`
files and sets up its child environment automatically.

**Input or receiver port already in use.** The launcher refuses to take the port. Close only
a process you own or change the endpoint configuration for both sides.

**No telemetry in the monitor.** Start the monitor before the simulator, confirm
host/ports and `enabled` flags, and keep both processes on the same selected
codec. EOT1 monitor cannot decode a custom layout.

**Commands are refused.** Confirm tracker input mode, monotonic sender sequence,
finite/range-safe values, camera ID, and packet codec. Measurement mode accepts
EOM2 plus EOT1 FOV; use `--tracker-input rates` for motor-rate commands.

**Motion stops after input ends.** This is the required timeout/decay fail-safe.
Send fresh commands/measurements at a rate comfortably inside the configured
timeout.

**Rates look irregular from packet arrivals.** Use embedded simulation time and
sequence for authoritative cadence. The supported paced baseline now uses the
paced emitter and final sender spacing; Linux kernel-timestamped loopback
arrival checks passed. Application receive-loop timestamps can still bunch if
the receiver thread is delayed. See [paced output](paced_output.md).

**50 fps warning or pacing failure.** `camera_50fps` is experimental. Do not
relax limits, lower fidelity, or report it as supported. Use the default profile.
