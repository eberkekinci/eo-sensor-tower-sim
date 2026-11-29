# Install a source checkout

Supported platforms:

- **Ubuntu 24.04 x86-64** is the reference platform and the only one that can
  certify timing.
- **Windows 10/11 x64** is supported. Build and tests are CI-verified, but
  the Webots runtime paths are not yet verified on Windows (see
  [known issues](../reference/known-limits.md)), and Windows timing evidence is
  non-certifying.

Both need Python 3.12, CMake 3.20+, a C++20 compiler (GCC on Ubuntu, MSVC on
Windows) and desktop OpenGL support. Every script is Python, so each command
below is identical on both systems once the environment is activated.
Webots and its stock assets are separate dependencies. Use an official R2025a
build containing the inclusive minimum commit in [runtime compatibility](runtime-compatibility.md).
That page explains acquisition, checksums, ancestry verification and offline setup.
Do not replace an existing simulator just to follow this guide.

## Obtain the source

For a clone, use the repository URL supplied with your source distribution:

```shell
git clone /path/to/source-repository eo-sensor-tower-sim
cd eo-sensor-tower-sim
```

A remote repository URL can replace the local path. For a source archive
(`tar` ships with both Ubuntu and Windows 10/11):

```shell
mkdir eo-source-review
tar -xzf /path/to/source.tar.gz -C eo-source-review
cd eo-source-review/eo-sensor-tower-sim
```

The archive's top directory defaults to `eo-sensor-tower-sim`; check its supplied
inventory if named differently. Run every command below from this source root.
**An archive needs no `git init`**, including for normal validation and local
worlds. Git is only required by the separate [distributor export workflow](../contributing/source-packaging.md).
Each checkout or extraction needs its own `.venv`, build, generated assets and receipt.
Do not copy these from another checkout.

## Install Python and native prerequisites

Install the system prerequisites once (this may need administrator rights).

On **Ubuntu**:

```shell
sudo apt install python3-venv cmake g++ make
python3 -m venv .venv
source .venv/bin/activate
```

On **Windows**, install Python 3.12 from python.org, CMake (for example
`winget install Kitware.CMake`), and Visual Studio 2022 or newer (Build Tools
or an IDE edition) with the *Desktop development with C++* workload. Then, in
PowerShell:

```powershell
py -3.12 -m venv .venv
.venv\Scripts\Activate.ps1
```

If PowerShell refuses to run `Activate.ps1` because running scripts is
disabled, allow local scripts once with
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, or skip activation and
call `.venv\Scripts\python` directly.

**Every other command in this documentation assumes this checkout's `.venv` is
activated**, so `python` means its interpreter on both systems. Activate it
again in each new terminal. You can also run a command without activating by
calling the interpreter directly: `.venv/bin/python` (Ubuntu) or
`.venv\Scripts\python` (Windows). Then install and check:

```shell
python --version
python -m pip install -e .
python -m pip check
python scripts/preflight.py setup
```

Expected: Python 3.12, a successful editable install,
`No broken requirements found`, then `Preflight OK: setup`. The preflight checks
the editable source, exact common dependencies, CMake, and a C++20 compiler: a
compile probe on Ubuntu, the Visual Studio C++ toolset on Windows.
Root `requirements.txt` owns the common pins. Do not use `sudo pip`.

Webots launches Python controllers using its Preferences → General → Python
command (`python3` by default on Ubuntu, `python` on Windows). Its Python
**major/minor must match `.venv`**. The run preflight checks that preference
before opening a scene. If it differs, choose the matching installed
interpreter when creating `.venv`, or correct that Webots preference. Python
3.12 is the validated choice; metadata allows newer Python, whose
dependencies/graphics still need local validation.

## Configure the runtime and generate assets

Pass your actual installation folder. Typical locations are
`/usr/local/webots` on Ubuntu and `C:\Program Files\Webots` on Windows.
On first setup, `configure.py` also finds Webots on its own through
`WEBOTS_HOME` or the standard folder:

```shell
python scripts/configure.py --webots-home /usr/local/webots
python scripts/configure.py --check
```

Expected: `Configuration OK`, the actual installed commit, its compatibility
floor and `8 ms baseline`. On Ubuntu, the system `webots` command must resolve to
that home. On Windows, the installer does not put Webots on `PATH`, so the
verified `webots.exe` is recorded by absolute path and launched from there.
Configuration saves ignored `.local/runtime.json` with identity, file fingerprints
and ancestry evidence, and generates `protos/generated/AnimatedMavic.proto`.
It checks the expected asset checksum before generation. The asset may come
from this workstation's Webots cache; otherwise first setup needs network access.
Later compatible commits need upstream comparison metadata or a local Webots
source checkout via `--webots-source`, as described in [runtime setup](runtime-compatibility.md).
Offline checks never infer ancestry from a release date.

Rerun configure after changing Webots, the minimum or an old receipt without
fingerprints. Do not copy or edit the receipt to bypass verification.

## Build, check and launch

```shell
python scripts/build.py
python scripts/preflight.py check
python -m unittest discover -s tests -v
python scripts/check_world_assets.py worlds/single_drone.wbt
python scripts/preflight.py run single_drone
```

Expected:

- `scripts/build.py` builds the native bridge in the operating system's own
  format and passes both native CTest suites. The bridge is
  `build/eo_net_bridge/libeo_net_bridge.so` on Ubuntu and
  `build/eo_net_bridge/eo_net_bridge.dll` on Windows.
- `Preflight OK: check`, then Python `OK`.
- `Preflight OK: run single_drone` with the actual Webots version/home.

Without the optional tracker extra, its OpenCV/UI modules explicitly skip;
this is base validation, not tracker certification. Normal checks validate source
and runtime behavior without applying distribution policy to your local worlds.
Run preflight also checks declared world assets against local files, the Webots
cache or HTTP availability. A cold cache may need network access when Webots
loads the scene; see [offline checks and recovery](../how-to/check-world-assets.md).
Preflight never starts Webots. Port checks are snapshots, and launchers recheck
their own endpoints before starting. Continue to [first run](first-run.md).

## Optional city and tracker

Only the city needs SUMO (tested 1.18.0). On Ubuntu, install it with
`sudo apt install sumo sumo-tools`. On Windows, use the official SUMO
installer, which sets `SUMO_HOME`. Then:

```shell
python scripts/preflight.py run moving_cars
```

This checks `sumo`, `netconvert`, Python `tools/traci`, the selected Webots
installation's stock `city_net` and the configured TraCI TCP port. Child settings
are supplied automatically. The other two worlds have no SUMO dependency.

Only the [tracker example](../../example_apps/tracker/README.md) needs OpenCV:

```shell
python -m pip install -e ".[tracker]"
python -m pip check
python scripts/preflight.py tracker
```

Use the **same** editable installation. The sole optional OpenCV-contrib pin is
in `example_apps/tracker/requirements.txt`. Preflight checks contrib CSRT/KCF,
the native bridge, configuration, display presence and all tracker receiver
ports. Display presence is checked on Ubuntu only; Windows always has a desktop.
Preflight does not open a window or certify a graphics driver. Even
`--headless-seconds` uses OpenCV graphics machinery, so on Ubuntu use a desktop
or Xvfb. Do not install a competing headless OpenCV distribution. Base
simulator/manual operation requires no OpenCV.

No manual `PYTHONPATH`, `WEBOTS_HOME`, `SUMO_HOME` or `EO_*` exports are needed.
See [troubleshooting](../how-to/troubleshoot.md) for repair steps; preserve failed
logs and choose a new output path for each retry. These steps check your local
setup; the [release checklist](../contributing/release-validation.md) also requires
a public-docs walkthrough on a separate machine.
