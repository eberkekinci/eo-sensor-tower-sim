# Contribute a world or scenario

For private/local authoring follow [create a world](../tutorials/create-a-world.md)
or [copy the supported city](../how-to/copy-a-city.md). A valid local world
works without Git or an export allowlist entry. Normal install/build/test/run
does not approve distribution. Keep personal source and ignored run evidence;
do not hide an unreviewed world's export error by silently excluding it.

To add a distributed example, use a separate working copy and follow these
steps. They prepare a source archive for review; publishing comes afterward.

1. Choose a named world (for example worlds/my_example.wbt) and its matching
   config/scenarios/my_example.yaml. Update the vehicle --example and Supervisor
   --scenario arguments, retain both timing arguments and common controllers.
   Keep unique target IDs/DEFs and document deterministic paths and scene needs.
2. Review every source/asset dependency and its notices. Add source revision,
   checksum, origin offsets/modifications and license terms to
   [asset provenance](../asset_provenance.md) and NOTICE when applicable.
   Do not redistribute stock/generated/downloaded assets or simulator binaries.
3. Add a named regression test for the contributed scenario, required DEFs,
   path hand checks, config/mirrors and dependencies. Existing
   tests/world_fixtures.py names the original three fixtures; **do not** make
   every unrelated local world conform to their geometry. Add to an appropriate
   named fixture set only when its shared assertions actually apply.
4. Follow [validation](../validation.md): focused and full normal tests, both
   native suites, real full-sensor packets/metadata/cadence, truth and safety,
   bounded queues, warnings and shutdown. Geometry/mount/physics/timing changes
   invalidate affected evidence. Record exact runtime identity; short smokes
   never replace affected capacity/120/600/1800 s gates. State expected/refuting
   GUI observations first, have someone check them in Webots, and save the result.
   Keep failed trials separate from passes and save logs/captures in ignored outputs.
5. Review the **exact** new paths, then add `worlds/my_example.wbt` as an individual
   line in release_allowlist.txt in the contribution copy. Existing config/,
   tests/, src/ and scripts/ policies cover their regular source files, but
   still review each change. Add every new public doc path individually; retain
   omission rules and never replace the three named worlds with `worlds/`.
6. From that copy's own Git root run the explicit checks below. The exporter
   enumerates tracked and non-ignored new source, so an unreviewed world must
   fail **before** this deliberate named-path addition. No staging is needed
   for enumeration. Git-free source remains valid for normal authoring but
   requires a separate maintainer Git-root fixture for export review.

```bash
.venv/bin/python -m unittest discover -s tools/release/tests -v
.venv/bin/python tools/release/package_release.py --check
.venv/bin/python scripts/package_release.py --output outputs/contribution_review/source.tar.gz
```

Require successful checks, then inspect the adjacent source.tar.gz.json: the
named world, matching scenario, tests/provenance must be present and no local
evidence/generated assets included. Extract into an unused directory and compare
those bytes/digests with reviewed source. The packager refuses existing outputs;
choose new names on retries. Main source/history need not be changed to perform
this review copy. Publishing requires a separate maintainer decision; see
[source packaging](../release_manifest.md).
