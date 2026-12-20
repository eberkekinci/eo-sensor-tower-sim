# Runtime setup

Use the official **Webots R2027a** release. Setup accepts an installation when
`webots --version` reports R2027a and its `resources/version.txt` says the same.
No commit check and no network access are needed.

The reference platform is Ubuntu 24.04 x86-64 with Python 3.12; only it can
certify timing. Windows 10/11 x64 is supported with the same commands. Its
build, tests and this setup on an installed R2027a are CI-verified, but
launching a world is not yet verified on Windows with R2027a, and its timing
evidence is non-certifying
(see [known issues](../reference/known-limits.md)). Timing results describe the
actual binary and workstation tested, so run the local checks after changing an
installation.

## Acquire the release

Download R2027a from the official
[Webots releases](https://github.com/cyberbotics/webots/releases/tag/R2027a) and
check its SHA-256 against the digest the release page lists for each asset.
The simulator is a separate dependency and is not included in the source archive.

On Ubuntu:

```shell
curl -fL --output /tmp/webots_2027a_amd64.deb \
  https://github.com/cyberbotics/webots/releases/download/R2027a/webots_2027a_amd64.deb
sha256sum --check <<'SHA256'
aeffbd9924152f5c18554027d131ba3b7a424e04892adffe8eac29cb1a3646cf  /tmp/webots_2027a_amd64.deb
SHA256
sudo apt install /tmp/webots_2027a_amd64.deb
```

On Windows, download `webots-R2027a_setup.exe` from the same release (for
example in a browser), check it and run the installer:

```powershell
Get-FileHash .\webots-R2027a_setup.exe -Algorithm SHA256
# expect 439AA7D95462597835356A1204DFED34885A9ADFDCE478F52FD24A507C59C72F
```

On Ubuntu, install `curl` if needed, or download the same package through your browser.

## Configure and check

Pass your installation folder: typically `/usr/local/webots` on Ubuntu, or on
Windows `C:\Program Files\Webots` (all users) or
`%LOCALAPPDATA%\Programs\Webots` (current user). On first setup, `configure.py`
also finds it through `WEBOTS_HOME` or those standard folders. On Ubuntu the
system `webots` command must resolve to the installation. On Windows the
installer does not add Webots to `PATH`, so setup records the verified
`msys64\ucrt64\bin\webots.exe` by absolute path and launches it from there.
From the source root after the [editable installation](installation.md):

```shell
python scripts/configure.py --webots-home /usr/local/webots
python scripts/configure.py --check
```

Setup checks that the version output and `resources/version.txt` both name the
configured release (`simulation.simulator_build.release_family`) and records
SHA-256 fingerprints of the installed launcher and `bin/webots-bin` (on Windows,
`webots.exe` and `webots-bin.exe`) in ignored `.local/runtime.json`. `--check`
and example launches compare these offline. Replacing or updating Webots changes
the fingerprints; rerun configure. No environment-variable setup is needed.

Webots keeps its preferences per release. Preflight reads the controller Python
command from the R2027a preferences (Preferences > General > Python command), so
set it there if you changed it for an earlier release.

The worlds and PROTOs keep their `#VRML_SIM R2025a` headers and their pinned
stock-asset URLs: R2027a opens them without warnings, and those assets are
unchanged in R2027a apart from their headers. Camera images are darker than on
R2025a, because R2027a fixed how PBR lighting scales with light intensity.

Configuration also verifies the separately pinned R2025a Mavic asset source and
generates `protos/generated/AnimatedMavic.proto`. The source can come from the
normal Webots asset cache; otherwise asset retrieval needs network access. See
[asset provenance](../reference/asset-provenance.md).

## Record the actual build

Each run records the Webots release and version text in `run.json`. Scorers
accept runs made on the configured release only.

Run the checks in [validation](../contributing/validation.md) after changing installations.
The default is 25 fps; the high-rate profile is experimental.
For `moving_cars`, install SUMO (tested 1.18.0): `sumo` and `sumo-tools` on
Ubuntu, or the official installer on Windows. The launcher
checks the matching installed `city_net`, supplies child-process settings itself,
and records SUMO version, seed and network hashes.
