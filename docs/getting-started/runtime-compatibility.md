# Runtime setup

Use an official **Webots R2025a build containing commit
`177f893596c338bec88095ecf6c513e3847b19f1` or a later descendant**. This is
an inclusive minimum revision, not an exact build pin. A newer date or a
lexicographically larger hash does not establish Git ancestry. Nightly and
release builds are both eligible within R2025a.

The reference platform is Ubuntu 24.04 x86-64 with Python 3.12; only it can
certify timing. Windows 10/11 x64 is supported with the same commands. Its
build and tests are CI-verified, but the Webots launch paths below are not yet
verified on a Windows installation, and its timing evidence is non-certifying
(see [known issues](../reference/known-limits.md)). The recorded validated reference is the
minimum commit itself. Later compatible builds are expected to work; timing
results describe the actual binary/workstation tested, so run the local checks
after changing an installation.

## Acquire a compatible build

Choose an R2025a package from the official [Webots releases](https://github.com/cyberbotics/webots/releases).
Older stable packages can predate the minimum; setup checks the commit rather
than trusting the release name alone. The simulator is a separate dependency
and is not included in the source archive.

For example, `nightly_10_11_2026`, commit
`f51cb7e4a624a5950289931ae917580488bdeac7`, was available and its ancestry
was verified during release review. This is one compatible download example,
not a new required pin. For Ubuntu, obtain its R2025a package and verify the
SHA-256 published by the upstream release metadata:

On Ubuntu:

```shell
curl -fL --output /tmp/webots_2025a_amd64.deb \
  https://github.com/cyberbotics/webots/releases/download/nightly_10_11_2026/webots_2025a_amd64.deb
sha256sum --check <<'SHA256'
35844547bce28f58f4a71efa93dc0a3433cf24f3f736a9043f17c46783d5659f  /tmp/webots_2025a_amd64.deb
SHA256
sudo apt install /tmp/webots_2025a_amd64.deb
```

On Windows, download the matching `webots-R2025a_setup.exe` asset of the same
release (for example in a browser), compare its SHA-256 with the upstream
release metadata, and run the installer:

```powershell
Get-FileHash .\webots-R2025a_setup.exe -Algorithm SHA256
```

On Ubuntu, install `curl` if needed, or download the same package through your browser.
Nightly assets can expire; use a later eligible R2025a build if this example is
no longer available. Check the checksum metadata for the package actually
downloaded. Setup still verifies its installed identity and ancestry.

## Configure and check

Pass your installation folder: typically `/usr/local/webots` on Ubuntu, or on
Windows `C:\Program Files\Webots` (all users) or
`%LOCALAPPDATA%\Programs\Webots` (current user). On first setup, `configure.py`
also finds it through `WEBOTS_HOME` or those standard folders. On Ubuntu the
system `webots` command must resolve to the installation. On Windows the
installer does not add Webots to `PATH`, so setup records the verified
`msys64\ucrt64\bin\webots.exe` (`msys64\mingw64\bin` in older builds) by
absolute path and launches it from there.
From the source root after the [editable installation](installation.md):

```shell
python scripts/configure.py --webots-home /usr/local/webots
python scripts/configure.py --check
```

Setup checks the installed commit file against version output when the latter
includes a commit, and requires the R2025a family. The minimum itself needs no
network check. For a later commit, setup asks the official upstream GitHub
comparison API to confirm the minimum is its ancestor and caches that evidence
in ignored `.local/runtime.json`. Setup also records SHA-256 fingerprints of
the installed launcher and `bin/webots-bin` (on Windows, `webots.exe` and `webots-bin.exe`); ordinary checks compare these
offline and require fresh setup if the files change. No authentication token is needed for this
public repository. If metadata is unavailable or rate-limited, setup fails with
an actionable retry/offline instruction instead of guessing from dates.

After setup, `--check` and example launches use the cached evidence offline.
Replacing Webots, using an older receipt without file fingerprints, or changing the minimum invalidates the applicable local
receipt; rerun configure. Ordinary users do not edit tracked configuration for
each newer compatible installation, and no environment-variable setup is needed.

For offline first-time ancestry verification, supply a local Webots Git checkout
containing both commits:

```shell
python scripts/configure.py --webots-home /usr/local/webots --webots-source /path/to/webots-source-checkout
```

Configuration also verifies the separately pinned R2025a Mavic asset source and
generates `protos/generated/AnimatedMavic.proto`. The source can come from the
normal Webots asset cache; otherwise asset retrieval needs network access.
Runtime compatibility does not change these asset/geometry references. See
[asset provenance](../reference/asset-provenance.md).

## Record the actual build

Each run records its actual commit, version, release family and compatibility
receipt in `run.json`. The console displays the actual installed commit rather
than the compatibility floor. Scorers accept eligible builds and retain their
actual identities; a newer build is not mislabeled as the reference build.

Run the checks in [validation](../contributing/validation.md) after changing installations.
The default is 25 fps; the high-rate profile is experimental.
For `moving_cars`, install SUMO (tested 1.18.0): `sumo` and `sumo-tools` on
Ubuntu, or the official installer on Windows. The launcher
checks the matching installed `city_net`, supplies child-process settings itself,
and records SUMO version, seed and network hashes.
