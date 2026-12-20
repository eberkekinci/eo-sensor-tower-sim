# Source packaging

The release source contains reusable controllers, one sensor-tower PROTO,
configuration, native transport, launch/validation tools, three example worlds,
a new-world template, tests, product documentation and legal/citation files.
`release_allowlist.txt` is the reviewed path list. This is a **distributor**
workflow, separate from normal install/build/test/run and local world authoring.
To install or use an archive, follow [installation](../getting-started/installation.md);
you do not need to initialize Git.

```text
AGENTS.md, CLAUDE.md, README.md, LICENSE, NOTICE, CITATION.cff
CONTRIBUTING.md, CHANGELOG.md, requirements.txt, release_allowlist.txt
config/
controllers/
docs/                  product and agent guides, interface and validation
external/udp_rtp/       project-authored transport library, apps and tests
native/eo_net_bridge/   frame-level Python bridge
protos/EoSensorTower.proto
protos/EoVehicleImu.proto
scripts/
src/                   installed shared packages and command implementations
example_apps/          external manual-control and optional tracker clients
examples/              reviewed focused integration and codec tutorial clients
tools/                 maintainer entry points
pyproject.toml          editable metadata reads the dependency lists
templates/new_world/
tests/
worlds/single_drone.wbt
worlds/multi_drone.wbt
worlds/moving_cars.wbt
```

## Included features

Three simultaneous cameras, separate full IMUs, scalar LRF, physical velocity-
commanded pan/tilt, continuous pan, finite-rate zoom, bounded queues, paced output,
operator authority/safety, EOM2 measurement control, persistent image offsets,
animated targets, seeded city traffic, replaceable non-video codecs and local
Supervisor truth. The 8 ms / 25 fps profile is the supported default; 50 fps stays
experimental. The existing OpenCV tracker is an optional external example application;
you can also connect your own client.

## Excluded local material

The archive excludes Git history, development-session prompts, handoffs,
implementation/milestone journals, transcripts, raw evidence, `results/`, logs,
CSV/NPZ, screenshots, SDP files, PID/port files, build products, virtual
environments, caches, editor settings, local simulator configuration and
downloaded/generated Webots assets. These files stay in local storage; packaging
does not delete them. [Known limits](../reference/known-limits.md) summarizes the measured
limitations relevant to running the simulation.

No simulator binaries or stock meshes/textures/PROTOs are redistributed. The
animated aircraft is reconstructed locally from pinned source. See
[asset provenance](../reference/asset-provenance.md) and [licensing](../reference/licensing.md).

## Build the review artifact

From the project root:

```shell
python -m unittest discover -s tools/release/tests -v
python tools/release/package_release.py --check
python tools/release/package_release.py --output outputs/release_review/source.tar.gz
```

The packager requires a Git checkout rooted at this source directory; it refuses
Git-free source and ancestor repositories with an explicit diagnostic. It checks tracked and non-ignored new files against the allowlist and
omission rules, skips deliberately deleted tracked files, rejects symlinks and
refuses existing outputs. Tar paths, owner/group, modes, timestamps, gzip header
and file order are normalized. File modes come from the Git index, and
`.gitattributes` stores text with LF line endings, so identical source produces
identical archive bytes on Ubuntu and Windows. The adjacent `source.tar.gz.json` records the archive
SHA-256 and every source file's size, mode and digest.

Extract into a new directory to review the source without local files or prior
history. Follow the normal installation and tests directly there, without Git.
For a separate clone acquisition check, a maintainer may initialize and commit
that reviewed current-source snapshot in a disposable fixture and clone it;
never substitute a stale development HEAD or change the main checkout's history.
See [clean-checkout validation](validation.md#clean-checkout-and-source-release).

A local `worlds/my_example.wbt` is deliberately not included by the three-world
allowlist. Its normal tests can pass while export fails. To distribute it,
review its source, configuration, tests and provenance and explicitly add its
named path to the distribution policy. Do not change the policy to `worlds/`
or silently filter the unreviewed file. You can keep authoring local worlds
without changing distribution policy. The [contribution checklist](../../CONTRIBUTING.md)
covers named paths, scenarios, provenance, tests and archive review.

## Publication review

Follow the [release checklist](release-validation.md), including the
public-docs walkthrough on a separate machine, version and change reporting, and
any unresolved checks. Creating an archive alone does not verify every workflow
or publish a release.

Before the first public push, inspect the archive inventory, clean-checkout
results, examples, packet customization coverage, Apache-2.0 license and external
asset notices, supported platform and known limits. In particular, disclose the
minimum-commit compatibility policy, actual tested build and experimental high-rate profile.

Before publishing, agree on the account, repository URL, visibility and exact
operation with the maintainer. For the first publication, use a reviewed source
snapshot with fresh history so private development journals cannot be recovered
from older commits. Keep the existing local repository's history intact.
