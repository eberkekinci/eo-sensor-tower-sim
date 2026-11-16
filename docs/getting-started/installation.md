# Install a source checkout

The tested platform is Ubuntu 24.04 x86-64 with Python 3.12, CMake 3.20+,
a C++20 compiler and desktop OpenGL support. Other platforms are unvalidated.
Webots and its stock assets are separate dependencies. Use an official R2025a
build containing the inclusive minimum commit in [runtime compatibility](../runtime.md).
That page explains acquisition, checksums, ancestry verification and offline setup.
Do not replace an existing simulator just to follow this guide.

## Obtain the source

For a clone, use the repository URL supplied with your source distribution:

```bash
git clone /path/to/source-repository eo-sensor-tower-sim
cd eo-sensor-tower-sim
```

A remote repository URL can replace the local path. For a source archive:

```bash
mkdir eo-source-review
tar -xzf /path/to/source.tar.gz -C eo-source-review
cd eo-source-review/eo-sensor-tower-sim
```

The archive's top directory defaults to `eo-sensor-tower-sim`; check its supplied
inventory if named differently. Run every command below from this source root.
**An archive needs no `git init`**, including for normal validation and local
worlds. Git is only required by the separate [distributor export workflow](../release_manifest.md).
Each checkout or extraction needs its own `.venv`, build, generated assets and receipt.
Do not copy these from another checkout.

## Install Python and native prerequisites

Install system packages once (package installation may need administrator rights):

```bash
sudo apt install python3-venv cmake g++ make
python3 --version
python3 -m venv .venv
.venv/bin/python -m pip install -e .
.venv/bin/python -m pip check
.venv/bin/python scripts/preflight.py setup
```

Expected: Python 3.12 on the tested platform, a successful editable install,
`No broken requirements found`, then `Preflight OK: setup`. The preflight checks
the editable source, exact common dependencies, CMake and a C++20 compile probe.
Root `requirements.txt` owns the common pins. Activation is optional; all commands
here explicitly use this checkout's interpreter. Do not use `sudo pip`.

Webots launches Python controllers using its Preferences → General → Python
command (`python3` by default). Its Python **major/minor must match `.venv`**.
Run preflight checks that preference before opening a scene. If it differs,
choose the matching installed interpreter when creating `.venv`, or correct
that Webots preference. Python 3.12 is the validated choice; metadata allows
newer Python, whose dependencies/graphics still need local validation.

## Configure the runtime and generate assets

For the tested simulator location (substitute your actual installation home):

```bash
webots --version
.venv/bin/python scripts/configure.py --webots-home /usr/local/webots
.venv/bin/python scripts/configure.py --check
```

Expected: `Configuration OK`, the actual installed commit, its compatibility
floor and `8 ms baseline`. The system `webots` command must resolve to that home.
Configuration saves ignored `.local/runtime.json` with identity, file fingerprints
and ancestry evidence, and generates `protos/generated/AnimatedMavic.proto`.
It checks the expected asset checksum before generation. The asset may come
from this workstation's Webots cache; otherwise first setup needs network access.
Later compatible commits need upstream comparison metadata or a local Webots
source checkout via `--webots-source`, as described in [runtime setup](../runtime.md).
Offline checks never infer ancestry from a release date.

Rerun configure after changing Webots, the minimum or an old receipt without
fingerprints. Do not copy or edit the receipt to bypass verification.

## Build, check and launch

```bash
.venv/bin/python scripts/build.py
.venv/bin/python scripts/preflight.py check
.venv/bin/python -m unittest discover -s tests -v
.venv/bin/python scripts/check_world_assets.py worlds/single_drone.wbt
.venv/bin/python scripts/preflight.py run single_drone
```

Expected: both native CTest suites pass, `Preflight OK: check`, Python `OK`,
then `Preflight OK: run single_drone` with the actual Webots version/home.
Without the optional tracker extra, its OpenCV/UI modules explicitly skip;
this is base validation, not tracker certification. Normal checks validate source
and runtime behavior without applying distribution policy to your local worlds.
Run preflight also checks declared world assets against local files, the Webots
cache or HTTP availability. A cold cache may need network access when Webots
loads the scene; see [offline checks and recovery](../how-to/check-world-assets.md).
Preflight never starts Webots. Port checks are snapshots, and launchers recheck
their own endpoints before starting. Continue to [first run](first-run.md).

## Optional city and tracker

Only the city needs SUMO (tested 1.18.0):

```bash
sudo apt install sumo sumo-tools
.venv/bin/python scripts/preflight.py run moving_cars
```

This checks `sumo`, `netconvert`, Python `tools/traci`, the selected Webots
installation's stock `city_net` and the configured TraCI TCP port. Child settings
are supplied automatically. The other two worlds have no SUMO dependency.

Only the [tracker example](../../example_apps/tracker/README.md) needs OpenCV:

```bash
.venv/bin/python -m pip install -e '.[tracker]'
.venv/bin/python -m pip check
.venv/bin/python scripts/preflight.py tracker
```

Use the **same** editable installation. The sole optional OpenCV-contrib pin is
in `example_apps/tracker/requirements.txt`. Preflight checks contrib CSRT/KCF,
the native bridge, configuration, display presence and all tracker receiver ports.
It does not open a window or certify a graphics driver. Even `--headless-seconds`
uses OpenCV graphics machinery; use a desktop or Xvfb. Do not install a competing
headless OpenCV distribution. Base simulator/manual operation requires no OpenCV.

No manual `PYTHONPATH`, `WEBOTS_HOME`, `SUMO_HOME` or `EO_*` exports are needed.
See [troubleshooting](../troubleshooting.md) for repair steps; preserve failed
logs and choose a new output path for each retry. These steps check your local
setup; the [release checklist](../contributing/release-validation.md) also requires
a public-docs walkthrough on a separate machine.
