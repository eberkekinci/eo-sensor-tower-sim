# Current handoff

Continue work in this repository, `eo-sensor-tower-sim`. The original
`simulation_workspace` is a preserved historical workspace; leave it unchanged.
On 2026-11-21 the owner selected a planned series: tracker interface, swappable
track controller and an offline tracking debugger. Step 01 (branch
`remove-rate-mode`) removed rate mode: trackers send EOM2 measurements and may
request zoom with EOT1 FOV, and the tracker port always refuses EOT1 MOVE,
CENTER and STOP. The internal motion-command/safety layer, OP1 authority and
measurement behaviour are unchanged; the moving_cars control check now runs on
measurements. The same branch makes a short pacing interruption recoverable:
the run stays invalidated, but pacing and output re-anchor and continue (more
than 5 within 60 s ends recovery). Step 02 (same branch) made the tower's track
controller swappable: `eo_tracking.controller.TrackController` subclasses are
selected by the `controller` block of tracking_control.json, the PID is the
default with bit-identical results (golden test) and its keys live in
config/controllers/pid.json, and controller faults stop the tower without
crashing it. Ubuntu live headless runs (default PID three times, the example
controller once) tracked with no controller faults. Step 03 (same branch) added
`run_example.py --debug-tracking`: truth plus per-step controller, packet and
frame recording under operator/tracking_debug/ (package `eo_debug`), a measured
and owner-confirmed truth timing rule (target from truth row k-1, tower poses
from row k) and performance evidence in docs/reference/tracking-debug.md. Step 04
(same branch) added the offline analyser, `scripts/analyze_tracking.py`
(`eo_debug.analysis`, tolerances in config/tracking_analysis.json): every link
of the loop checked against truth, stable finding ids, a cause-first verdict,
validated by synthetic closed-loop faults (tests/synthetic_tracking_run.py) and
by real runs. It also added `truth_targets.json`, fleet readback columns (they
proved cars and pedestrians use truth row k), traffic truth for SUMO slots
0..maxVehicles-1, the `loop_model()` contract, `run_example.py
--track-controller` and `tools/validation/run_tracking_smoke.py` (a plain
headless station tracks scenery in single_drone). Step 05 (same branch) added
`tracking_analysis/report.html`: a self-contained offline report (vendored
Apache ECharts 6.1.0 in third_party/echarts/, verified and hash-tested) with the
verdict, findings, skipped checks and 22 charts with stable ids
(`eo_debug.analysis.findings.CHART_IDS`); the owner approved its look on
2026-11-22. Step 06 (same branch, 2026-11-24..26) added the debug-only truth
stream (`run_example.py --truth-stream`, EOT1 type 8 on port 5716, sent by the
scene Supervisor from a worker; the tower never opens it; no measurable pacing
cost), the oracle tracker (`example_apps/oracle_tracker`,
`scripts/run_oracle_tracker.py`, 13 injectable tracker faults, truth maths
shared with the analyser through `Truth.from_arrays`), compare mode
(`analyze_tracking.py RUN_A --compare RUN_B`, tracker or controller swap) and
the validation matrix (`tools/validation/validate_tracking_debugger.py`; 15 of
15 cases pass on Ubuntu). `controller.reset_storm` now counts only
steady-tracking resets. The series is complete: the owner checked it and merged
it into `main` on 2026-11-27 (PR #3, merge commit 73c4089; the branch is
deleted). On 2026-12-07 the owner selected a
new series, configurable towers (branch `configurable-towers`): the tower becomes
a configurable type the vehicle can carry copies of, with cameras placed by
config. Step 1 updated the requirements, frames and architecture pages to the
tower-layout model, added a golden test of today's single-tower behaviour and a
run scorer, and recorded a live baseline; behaviour is unchanged. Step 2
renamed the cameras to cam1/cam2/cam3 and replaced config/gimbal.yaml with
config/towers.yaml (tower types and towers; `eo_acquisition.layout`), with the
payload IMU, LRF and position sensors in the tower type and a camera catalog with
fixed ids in sensors.yaml. Readers still receive one tower's values in the old
document shapes (`VehicleLayout.legacy_documents`). Step 3 made EoSensorTower a template (named towers, 1–3 camera slots, a device-name prefix), moved the vehicle IMU into its own EoVehicleImu node, and had the launcher write physical and camera FOV fields from YAML; behaviour is unchanged. Step 4 split the tower controller into a vehicle level and one `TowerRuntime` per tower (`eo_runtime.controllers.tower_runtime`), with per-tower device slices, port blocks (`network.port_block_step`; `network.yaml` telemetry split into `vehicle`/`tower`) and only the carried cameras streamed; the shipped layout is unchanged. Step 5 made every consumer follow the configured camera set (clients, run checker, monitor, debugger, validation tools; camera colour derived from `output`; tools that need a particular camera refuse clearly), closing milestone 1: one tower, 1–3 cameras, colour and presets as settings, shipped layout unchanged. Milestone 2 (branch `configurable-towers-m2`) step 6 lifted the one-tower limit: up to three towers, each a full copy with its own device and frame prefix (`tower_b/`), port block, safety, operator, track controller and results directory (`operator/<tower>/`); the launcher adds copied tower nodes to the world (`geometry.tower_def`), `eo_runtime.placement` refuses towers that can meet or block a camera at home, clients take `--tower`, and `dual_drone` is the two-target example. Step 7a made the debug tools per tower: `analyze_tracking.py --tower`/`--all-towers` (a tower view of the frames and truth, `tracking_analysis_<tower>/`), the oracle on its camera's tower with a scene-truth copy per tower, the monitor on every tower and per-tower command-channel diagnostics; the validation tools then still measured on the first tower (step 11 moved them to the tower that carries their cameras). Step 7b added stacked towers: `mount.parent` may be `<tower>/sensor_head` (the upper tower rides the lower pan and tilt; the launcher nests its node in `EoSensorTower.headSlot` with a spacer; `placement.riding_problems` samples the lower tilt range; its joints move only on command) or `<tower>/tower_base` (fixed to the vehicle; vehicle-frame node pose and a bracket, `placement.bracket_parts`); the analyser's tower view keeps the carrying chain as `mount:*` frames, and the encoder check reads the carrying tower's recorded angles. Step 8 closed milestone 2: the reference docs, tutorials and example READMEs describe several, fixed-stacked and riding towers, and the how-to lists the known limits. Step 9 gave every tower's port block its own vehicle_imu copy and its own sensor_geometry tree (its frames, its carrying chain and `vehicle_imu`; `geometry.tower_geometries`), so each tower's station and oracle receive them, and three towers' geometry fits one datagram again. Step 10 fixed two debugger misreadings seen on copied and riding towers: the controller direction check fits against the error the controller acts on (zero inside its deadband), and an oscillation the base drives (vehicle or carrying tower) is reported as forced by the base (`forced_by_base`), not as the loop's own. Step 11 moved the validation tools to the tower that carries their cameras (`config_loader.camera_tower`; `check_truth_alignment.py` reads that tower's truth columns, recording and mounts and writes `tower.json`), and `score_run_baseline.py --traces` compares every tower's steps. Step 12 bumped EOT1 to version 2: gimbal state reports camera 3's active FOV (`active_fov_cam3_rad`), and camera 3 zooms (presets 6/8/10°, default 8°); any camera may be zoomable or fixed. Step 13 made the placement check model the vehicle (`placement.VEHICLE_PARTS`, the Pioneer 3-AT's collision shapes; bases and bracket posts are mounts that may stand in the deck; one tower is checked too; the home-view cone test is exact) and made brackets and spacers aluminium Solids with collision boxes whose mass merges into the carrying body (`geometry._mount_solid`). Step 14 closed the fix series: the docs and known limits match steps 9–13 (the known-limits page points to the multi-tower limits), and the unit, release and package checks pass. Read [project rules](project.md),
[requirements](../reference/requirements.md) and [engineering lessons](../reference/engineering-lessons.md)
before changing behavior. Work as one agent unless explicitly authorized otherwise.

Repository/documentation milestones M1–M5 are closed and passed. M6 local work
is complete, but its formal exit remains pending the public-docs walkthrough on
an independent graphics-capable machine. No such environment was available.
Another extraction on this workstation does not satisfy that requirement.
Private version control is in use; no public release or release tag is implied.

Keep the supported 8 ms / 25 fps default, simultaneous cameras, physics-driven
gimbal, approved authority/safety behavior and existing GUI approvals. The
50 fps profile remains EXPERIMENTAL. Ground-truth tracking-error reporting is the
offline analyser (`scripts/analyze_tracking.py`, [debug tracking](../how-to/debug-tracking.md)).
The runtime is the official Webots R2027a release (2026-12-20; it replaced the
R2025a minimum-commit policy, which needed nightlies). Setup checks the release
name, not a commit. A trial on R2027a gave bit-identical physics and control
traces and the same pacing; camera images are darker (Webots PBR lighting fix),
accepted by the owner. Worlds keep their `#VRML_SIM R2025a` headers and pinned
stock-asset URLs on purpose: R2027a opens them without warnings and the assets
are identical. The paced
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
see [known limits](../reference/known-limits.md). Its run outputs stay in that PC's ignored
`outputs/win_*` directories.

Publishing requires a separate instruction. Do not initialize another repository,
change visibility, tag a release or push new work without authorization for that
operation. When a separate machine becomes available, finish the documented
[release-validation walkthrough](../contributing/release-validation.md) and
record actual results before marking M6 passed.
