# Check world assets before launch

Webots worlds can refer to stock PROTOs hosted by Cyberbotics. If a dependency
cannot load, Webots may continue with an incomplete scene. A missing `Floor`
means missing collision ground, which can make the vehicle fall. A successful
process exit alone does not establish that the scene loaded correctly.

Finish [installation and configuration](../getting-started/installation.md)
first. From the source root, check the selected world before starting a finite
receiver or tracker:

```shell
python scripts/check_world_assets.py worlds/single_drone.wbt
python scripts/preflight.py run single_drone
```

The checker follows local `EXTERNPROTO` references recursively, including the
generated aircraft and tower. For each declared HTTP(S) PROTO it accepts an
existing URL-keyed Webots cache entry with a PROTO header, or checks HTTP
availability with HEAD. Servers that refuse HEAD are retried with a one-byte
Range GET whose response is closed without reading the body. No assets are
written to the Webots cache. Webots performs its own downloads when it loads
the world.

`preflight.py run NAME` and `run_example.py NAME` perform the same dependency
check before starting Webots or creating run outputs. Missing local files,
invalid cache entries and unavailable remote declarations stop launch. A
successful availability check is a snapshot; a later download can still fail.

## Inspect an offline cache

```shell
python scripts/check_world_assets.py worlds/single_drone.wbt --no-network
```

Expect `Assets OK` and exit 0 when every declared dependency is local or cached.
`NOT_CACHED` or another unavailable dependency gives exit 1. Invalid arguments,
configuration or report-file errors give exit 2. Omit the world arguments to
check all non-hidden `.wbt` files in this checkout, including local worlds.

The default cache is `~/.cache/Cyberbotics/Webots/assets` on Ubuntu and
`%LOCALAPPDATA%\Cyberbotics\Webots\cache\assets` on Windows (unverified); filenames are
the SHA-1 of the full dependency URL. `--cache-dir PATH` inspects a different
cache without modifying it. `webots://` references require `--webots-home PATH`
for the standalone command; launch preflight uses its configured installation.
A remote PROTO reference is not rewritten to another build's installed file.

If a required file is absent, allow Webots to download assets while connected,
or make the matching populated cache available under the destination's Webots
cache. Keep stock assets out of this repository and follow their licenses.
If a cache entry is empty or contains an error page, preserve it under another
name before letting Webots fetch it again. The checker never deletes or repairs
cache contents. A missing generated `AnimatedMavic.proto` needs
`python scripts/configure.py`.

## Save a report and adjust the probe timeout

Choose a fresh report path:

```shell
python scripts/check_world_assets.py worlds/single_drone.wbt --no-network --write-json outputs/assets_01.json
```

Existing report files are refused. `config/assets.json` sets
`network_timeout_s`, default 6.0 seconds per HTTP operation, finite and greater
than zero up to 30. `--timeout SECONDS` overrides it for a standalone check.
A cold city cache has many declarations, so finish preflight before starting
clients with short wall-time timeouts. This startup-only timeout does not alter
simulation sampling or pacing.

## Limits of the check

Only declared PROTOs in the selected worlds and their local PROTO dependencies
are checked. Remote PROTO bodies, their transitive downloads, meshes, textures,
VRML validity and actual render/physics behavior are outside the check. A cache
header is a plausibility check, not a content digest or provenance guarantee.
`Assets OK` with online entries means downloadable, not offline-ready. For an
offline deployment, also load the complete scene with its populated cache and
verify it there. Continue with [recording and checking a run](validate-and-record-a-run.md)
and inspect the actual scene when making spatial changes.
