# Review a source candidate for release

Use this checklist when preparing a source release. The
[validation guide](../validation.md) covers tests and timing limits;
[source packaging](../release_manifest.md) explains file review, exclusions and
archive creation. A successful build or archive is only part of the review.
Include failed checks and anything still unverified in the report.

## Establish source and change scope

Compare the working source, including uncommitted and new files, with the last
reviewed inventory. Save a snapshot, diffs, Git state and previous test results
before editing. The exporter reads tracked and non-ignored new files directly,
so there is no need to stage or commit just to make an archive. Review files
covered by directory rules as well as individually listed worlds and documents.

List the workflows you need to check before rerunning them. For each one, note
the guide and command, expected result, source and environment, previous results,
new observations, fixes and a PASS, FAIL or UNVERIFIED status. Keep a separate
status for the independent walkthrough. Earlier checks still cover geometry,
views, signs, controls and animation that have not changed; record which source,
simulator and machine those results apply to.

Test each change as you work. On the final source, run the normal suite, the
exporter tests and source check, both native suites and a full-sensor smoke for
each built-in world. Run heavy suites and scenes one at a time. Include any app,
socket, configuration or authoring checks affected by the edits. Check complete
video and matching metadata, all telemetry streams, warnings, queues, control,
safety and shutdown. Webots exit 0 alone is insufficient, and skipped optional
tests do not validate the tracker. Compare source hashes before and after the
checks, then compare them with the final archive.

Changes to timing, physics, optics, queues or scene load require new performance
measurements: rerun sustained capacity and the 120/600/1800 s paced and kernel-
arrival tests against the same acceptance limits. Otherwise, cite earlier long
runs with their simulator and machine details. Documentation-only edits do not
require those long tests. Short smokes and visual checks cannot replace them.
The 50 fps profile is still EXPERIMENTAL after its failed long-run timing test.

## Independent public-docs walkthrough

Arrange access to a separate machine with working graphics before starting the
walkthrough. Record how the source was obtained and its digest, the new .venv and
build, Webots version and file hashes, ancestry check, OS, CPU, GPU, driver,
display, SUMO version and any reused assets or caches. Extracting another copy on
the development workstation checks reproducibility but does not meet this
separate-machine requirement. Leave existing installations and caches intact.
If the machine or a required workflow is unavailable, complete the other checks
and mark that row UNVERIFIED. Say what was reused and what is needed to finish;
release readiness stays open.

Follow only the public guides during the walkthrough, without private test
harnesses, previous captures or undocumented environment settings. Note where you
get stuck, what you expected and what happened before looking at source to find
a fix. If the same developer performs the walkthrough on a separate machine,
record that too: a separate environment and a separate reviewer are different
forms of verification.

| Journey / public entry | Required independent observations |
|---|---|
| [Installation](../getting-started/installation.md) | Clone and Git-free archive, each own editable setup/configure/generated assets/native build/tests, no manual exports; disclose system/runtime/cache reuse |
| [First run](../getting-started/first-run.md), [worlds](../examples.md), [manual app](../../example_apps/manual_control/README.md) | All three worlds, live manual status/nudges/center/STOP, console reconnect, pause/quit/clean shutdown and output discovery |
| [Receive](../tutorials/receive-streams.md) | Complete three-camera frames with matched metadata, all telemetry decoders, exact embedded cadence/sequences, no loss/drop/error, clean bounded shutdown |
| [Measurements](../tutorials/measurement-control.md), [rates](../tutorials/rate-control.md) | Both accepted input modes, correct authority, deliberate refusals, clear/loss, timeout/decay, STOP barrier, explicit resume, final Manual/zero demands/wheels |
| [Config](../how-to/change-configuration.md), [codec](../how-to/custom-codecs.md) | Applied setting vs mirror/declaration, actual custom peers/default fallbacks, safety and exact restoration with baseline recheck |
| [Author](../tutorials/create-a-world.md) | Create my_example, edit its path twice, launch it, complete sensor/truth evidence, normal tests without Git/export shortcuts; preserve files |
| [Optional tracker](../tutorials/example-tracker.md), [client](../tutorials/build-a-control-client.md) | Same-environment optional install, operation/clear/STOP/reconnect; small separately implemented client from the public contract with manually supplied pixels and matched frames, authority/loss/STOP |

Write the small client's control flow from the public contract. It may use the
existing transport and projection libraries, with that reuse recorded, but copying
the demonstration client does not test whether the documentation is sufficient.
Use manually supplied pixels and matched frames; this exercise does not need a
new appearance algorithm, automatic selection or Supervisor truth. Save the
client source and packet/status observations. For new visible behavior, state
what you expect and what would show a mistake before looking in Webots, then
have those observations checked. Reuse earlier visual checks for unchanged parts.
Fix any problems found, rerun the affected checks and identify which results are
new and which were reused.

## Development version and candidate identity

[pyproject.toml](../../pyproject.toml) is the sole package-version authority.
The current development identifier does not designate a public release or make
two working trees identical. After installation compare declared/installed values:

```bash
.venv/bin/python - <<'PYCODE'
import importlib.metadata, pathlib, tomllib
source = tomllib.loads(pathlib.Path('pyproject.toml').read_text())['project']
installed = importlib.metadata.version(source['name'])
print('source:', source['version'], 'installed:', installed)
assert installed == source['version'], 'Refresh this checkout editable installation'
PYCODE
```

Keep changes under [Unreleased](../../CHANGELOG.md) until a release is agreed;
add its version, date, tag and links when they exist. Wire and app identifiers
have their own compatibility meaning and do not need a bump for prose edits.
Identify test results by the source inventory and digests as well as the commit
and working changes. Keep common dependency pins in requirements.txt and the
optional OpenCV pin in its tracker requirements file.

## Final review and decision

Create one clearly identified **local** source candidate using
[source packaging](../release_manifest.md#build-the-review-artifact). Inspect
archive bytes as well as policy: safe regular-file paths, exact inventory/digests/
modes, only named worlds, legal/citation/provenance content, resolving links and
reviewed new files. Confirm no stock/generated assets, binaries/builds, captures,
logs, credentials, private plans/history/evidence or environments are included.
Extract to a new directory and compare every member to reviewed source. Prior
archives/failed attempts stay preserved; label which digest is current.

Write a review report that someone else can assess. Include changed files,
design decisions, commands and measured results, source/archive hashes, simulator
and machine details, reused dependencies, walkthrough findings, visual checks,
failures and limitations. Distinguish previous, new and missing results. Record
completion of the planned work separately from release readiness: a missing
independent walkthrough leaves both open even if local checks pass. List exactly
what remains to verify or decide, and label the archive as a local candidate.

Before publishing, get the maintainer's approval for the account, repository URL,
visibility and exact push, tag or release operation.
