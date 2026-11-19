# Current handoff

Continue work in this repository, `eo-sensor-tower-sim`. The original
`simulation_workspace` is a preserved historical workspace; leave it unchanged.
No next feature session has been selected. Read [project rules](project.md),
[requirements](../requirements.md) and [engineering lessons](../reference/engineering-lessons.md)
before changing behavior. Work as one agent unless explicitly authorized otherwise.

Repository/documentation milestones M1–M5 are closed and passed. M6 local work
is complete, but its formal exit remains pending the public-docs walkthrough on
an independent graphics-capable machine. No such environment was available.
Another extraction on this workstation does not satisfy that requirement.
Private version control is in use; no public release or release tag is implied.

Keep the supported 8 ms / 25 fps default, simultaneous cameras, physics-driven
gimbal, approved authority/safety behavior and existing GUI approvals. The
50 fps profile remains EXPERIMENTAL. Ground-truth tracking-error reporting stays
deferred. Runtime eligibility uses the inclusive R2025a minimum commit in current
configuration, superseding the old workspace's exact nightly pin. The paced
emitter and final sender spacing are active in the baseline.

The migration restored declared world-asset checking at startup and retained
past failure mechanisms in the engineering lessons. It did not change control,
physics, sensor timing or visual assembly. New spatial changes require their own
predicted GUI observation and confirmation; unchanged approvals need no replay.

Local migration inventories, reports and handoff are under
`.local/migration_closeout/`; archived original reports, result evidence and Git
bundle are under `.local/legacy_reference/`. These directories are ignored and
are not available from a GitHub clone. Preserve them when moving workstations.
Inspect their manifests before sharing; they include private local history and
failed runs. Source exports intentionally exclude those archives and downloaded
stock assets. Source installation uses this checkout's own editable environment,
runtime receipt, generated aircraft and native build.

Windows work continues on the `windows-support` branch. A 2017-era Windows 11
PC with a per-user R2025a nightly (UCRT64 layout) and Python 3.14 completed
setup, native build, tests, paced `single_drone`/`multi_drone` runs with
complete received streams, and interactive console and tracker checks. The
city runs below real time on that PC, and Ctrl+C shutdown is still unverified;
see [known limits](../known_issues.md). Its run outputs stay in that PC's ignored
`outputs/win_*` directories.

Publishing requires a separate instruction. Do not initialize another repository,
change visibility, tag a release or push new work without authorization for that
operation. When a separate machine becomes available, finish the documented
[release-validation walkthrough](../contributing/release-validation.md) and
record actual results before marking M6 passed.
