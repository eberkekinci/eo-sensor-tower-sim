# Changelog

## Unreleased

Changes since 0.1.0 are collected here. The package version is in
[pyproject.toml](pyproject.toml).

## 0.1.0 - 2026-12-21

First release. The entries below record development before it; "Breaking"
marks a change relative to earlier development snapshots, not to a release.
Requires the official Webots R2027a release. Ubuntu is the timing-certified
platform. On Windows, setup is CI-verified on R2027a; worlds have run there
only on R2025a (see [known limits](docs/reference/known-limits.md)). The 50 fps
profile is EXPERIMENTAL.

- **Breaking: Webots R2027a.** The simulator is now the official Webots R2027a
  release instead of an R2025a build at or after a minimum commit (which needed
  nightlies). Setup checks that `webots --version` and `resources/version.txt`
  both report R2027a; the commit check, its upstream comparison and
  `--webots-source` are gone. `config/simulation.yaml` `simulator_build` keeps
  `policy: release`, `channel` and `release_family`; `minimum_commit`,
  `validated_commit` and `repository` are removed. `run.json` records the
  release and version text instead of a commit, and scorers accept runs on the
  configured release only. Preflight reads the controller Python command from
  the R2027a preferences. Rerun `python scripts/configure.py` after installing.
  On R2027a, physics and control traces are bit-identical to R2025a and pacing
  is unchanged, but camera images are darker (Webots fixed PBR lighting: lit
  surfaces about 11–19 % darker, sky unchanged). Worlds keep their R2025a headers
  and pinned stock-asset URLs.

- **Configurable towers, milestone 2: tower copies, per-tower debug tools,
  stacked and riding towers.** A layout
  can carry up to three towers, each a full copy of its type with its own
  devices (`tower_b/pan_motor`, ...), frames (`tower_b/sensor_head`, ...), safety
  layer, operator and track controller, and its own port block (block k shifts
  the tower's OP1, tracker and tower telemetry ports by k × 1000; cameras keep
  theirs). The launcher adds the extra tower nodes to the
  run's world, so worlds are unchanged. Preflight refuses towers whose swept
  volumes can meet and cameras that look across another tower at home. Only the
  first tower's operator drives the wheels; OP1 `DRIVE` on another tower is
  refused. A copied tower writes its results under `operator/<tower>/`,
  `controller_steps.csv` gains per-tower command columns and `ground_truth.csv`
  gains `<tower>_sensor_head_*` columns. `--debug-tracking` records every tower.
  The operator station and example tracker take `--tower`; the station draws
  the laser mark from its tower's frames. `vehicle_imu` and `sensor_geometry`
  are sent to every tower's port block (`tower_b`: 6711 and 6715), so each
  tower's station and oracle receive them; each block's geometry carries that
  tower's frame tree (its frames, its carrying chain and `vehicle_imu`), since
  three towers' full tree is larger than one datagram. New example
  `dual_drone` (two targets) and how-to
  [run two towers on the vehicle](docs/how-to/use-two-towers.md). The debug
  analysis takes `--tower` or `--all-towers` (`tracking_analysis_<tower>/`); the
  oracle works on the tower that carries its camera, with a scene-truth copy per
  tower (port + block × 1000); the stream monitor listens to every tower; a
  copied tower's rejected tracker datagrams log as `tower_b/command_channel`.
  The validation tools measure on the tower that carries the cameras they need
  (`check_truth_alignment.py` also checks that tower's truth columns), and
  `score_run_baseline.py --traces` compares every tower's recording. A tower can
  ride on an earlier tower's sensor head (`mount.parent: tower_a/sensor_head`):
  the lower pan and tilt carry it, its own joints move only when commanded, the
  launcher nests it in the lower head (`EoSensorTower.headSlot`) and the
  placement check tests it against the lower tower over its tilt range. A tower
  can also stand fixed on an earlier tower's base (`tower_a/tower_base`), with a
  launcher-drawn bracket. The default single-tower layout is unchanged.

- The tracking debugger's controller direction check fits against the error
  the controller acts on: zero inside its deadband. Previously, arrivals
  inside the deadband (most of them on a well-tracked axis) could tip the fit
  to a false `controller.wrong_direction`. The reported response is now the
  controller's gain (about −8/s for the default PID). An oscillation the
  tower's base drives (the vehicle, or a carrying tower's nudges under a
  riding one) is reported as forced by the base, with the share the tower
  removed, instead of as a loop oscillation.

- **Breaking: EOT1 version 2. Camera 3 zooms.** Gimbal state (type 5) gains
  `active_fov_cam3_rad` after camera 2's (payload offset 72; 100 bytes, was 92),
  and every EOT1 header carries version 2. A version-1 receiver rejects every
  datagram as `bad_version`, so update receivers with the simulator. Camera 3
  now zooms through presets 6/8/10° and starts at 8° as before. Any camera may
  be zoomable or fixed: `fov_commandable: false` with a `fixed` FOV still keeps
  a camera fixed for the run. The scripted scenario steps camera 3's presets
  too.

- The placement check models the vehicle (the Pioneer 3-AT's collision
  shapes), also for a single tower: it refuses a tower sunk into the vehicle
  (a base may stand in the deck, but its top must rise above it), a head that
  can swing into it and a camera that sees it at home. The home-view test is
  now exact near the camera. Brackets and spacers are aluminium Solids with
  collision boxes; Webots merges their mass into the vehicle or the lower tilt
  assembly (a stacked example's bracket adds about 4.2 kg to the vehicle).

- **Configurable towers, milestone 1:** the tower is now a configurable type in
  `config/towers.yaml`, and the vehicle layout lists the towers it carries (one in
  this release). A tower carries one to three of the catalog cameras (`cam1`,
  `cam2`, `cam3`), and colour and FOV presets are camera settings. Every consumer
  follows the configured camera set: the world built for the run, the streams,
  the run checker, the stream monitor, the example tracker, the operator station
  and the tracking debugger. See
  [change which cameras a tower carries](docs/how-to/change-tower-cameras.md).
  Breaking config changes, detailed below: `gimbal.yaml` → `towers.yaml`, the
  camera renames, and the network telemetry split. The shipped layout behaves as
  before: the layout golden is unchanged, and live runs reproduce the previous
  traces bit for bit.

- A camera's `output` in `config/sensors.yaml` now sets its colour end to end:
  the wire format, the metadata pixel code and how the example clients decode
  it. `network.outbound.video.<camera>.source_format` is no longer shipped. It is
  optional, and startup refuses it if it disagrees with `output`. The example
  clients decide colour from the camera's configured output instead of
  "camera 1 is colour". The example tracker and operator station handle only the
  carried cameras: `tracker.ui.initial_selected_camera` must be a carried camera,
  the station refuses to select an absent one, and zoom on a fixed camera names
  the cameras that can zoom. `eo_net_monitor`, `check_scenario_run`,
  `receive_streams` and the moving-cars pacing scorer expect only the carried
  cameras. Validation tools that need a particular camera
  (`run_tracking_smoke.py`, `check_truth_alignment.py`,
  `validate_tracking_debugger.py`, `probe_moving_cars_control.py`,
  `control_client.py`) refuse clearly when the tower doesn't carry it. The pipeline
  creates queues only for carried cameras. OP1 zoom on a carried fixed camera now
  says "has a fixed FOV" instead of "is not on this tower".

- **Breaking (config):** `network.outbound.telemetry` in `config/network.yaml` is
  split into `vehicle:` (`vehicle_imu`, `sensor_geometry`, `scene_truth` and any
  custom protocol's extra channels) and `tower:` (`payload_imu`, `lrf_range`,
  `pan_tilt_state`, `gimbal_state`), and `network.port_block_step: 1000` is new.
  The tower controller now runs one runtime per configured tower. Tower k (its
  `port_block`) uses each per-tower port, the tracker input and the OP1 port plus
  k × `port_block_step`. Block 0 keeps every shipped port. Cameras keep their
  ports wherever they are mounted, and any port collision is refused. A tower now
  streams only the cameras it carries (`towers.<tower>.cameras`). A gimbal-state
  FOV slot whose camera is not on the tower reports NaN. FOV requests, EOM2
  measurements and OP1 zoom naming a camera that is not on the tower are refused
  and counted. A catalog camera must be named `cam<id>`. Clients that read
  `network.yaml` directly use `eo_network.config.telemetry_entries`. With the
  shipped layout, the wire, the results and the traces are unchanged (a live run
  reproduces the previous traces bit for bit).

- **Breaking (worlds):** the vehicle IMU leaves `EoSensorTower` and becomes its
  own `protos/EoVehicleImu.proto` node. Add
  `DEF EO_VEHICLE_IMU EoVehicleImu { }` to the vehicle's `extensionSlot`, before
  the tower, in your own worlds (the shipped worlds and the new-world template
  have it). `EoSensorTower` is now a template: `towerName` (default `tower_a`)
  names the configured tower it is, `cam1Present`..`cam3Present` decide which
  camera slots exist, `devicePrefix` is prepended to device names, and
  `cam3FixedFovRad` is renamed `cam3DefaultFovRad`. The launcher now also writes
  pan/tilt sizes, masses and inertias, damping, motor torque and velocity, and
  each camera's FOV envelope from `config/towers.yaml` and `config/sensors.yaml`,
  so a world must not set those fields; the values are unchanged and a live run
  reproduces the previous traces bit for bit.

- **Breaking:** `config/gimbal.yaml` is replaced by `config/towers.yaml`, which
  declares tower types and the towers the vehicle carries. Its content is the
  `standard` tower type: `gimbal.tower` becomes `structure` (the vehicle mount moves
  to `towers.tower_a.mount`), and the other sections keep their names. The payload
  IMU, LRF and pan/tilt position sensors move from `sensors.yaml` into the type's
  `sensors`. `sensors.yaml` keeps the camera catalog, where each camera gains a
  fixed `id`, and the vehicle IMU. A tower lists the catalog cameras it carries
  (one to three) and may override any type value. Every value is unchanged, and
  so is behaviour: the layout golden is equal and a live run reproduces the
  previous traces bit for bit. This release supports one tower mounted on the
  vehicle; the loader refuses more towers and stacked mounts. Errors name the
  `towers.yaml` key.

- **Breaking:** the cameras are renamed `cam1`, `cam2` and `cam3` (were
  `cam1_rgb`, `cam2_mono`, `cam3_mono`), because color becomes a camera setting.
  The new names apply to Webots device names, `sensor_geometry` frame names (so
  the geometry version changes), configuration keys in `sensors.yaml`,
  `network.yaml` (video, metadata, SSRC), `pipeline.yaml` and the example
  tracker's `tracker.yaml`, stream names in logs and SDP files, and clients that
  look frames up by name. Camera IDs, ports, SSRC values and every other wire
  field are unchanged. Rename these keys in your own configuration files and
  scripts.

- Configurable towers, step 1 (spec and baseline; no behaviour change). The
  requirements now describe the tower layout: tower types and towers in
  `config/towers.yaml`, a camera catalog (`cam1`/`cam2`/`cam3`, IDs 1–3) placed
  one to three per tower, one LRF and payload IMU per tower, one vehicle IMU, and
  port block 0 keeping today's ports and names. One tower per layout for now.
  `tests/test_tower_layout_golden.py` pins today's configuration-derived behaviour
  (frame tree and its wire bytes, managed PROTO fields, launch worlds, device
  table, acquisition, control, network and pipeline configuration, one datagram
  per telemetry kind, scripted and keyboard commands). The new
  `tools/validation/score_run_baseline.py` summarises runs (lateness per
  camera-cycle position, catch-up, controller work, stream counts) and compares
  two runs' traces.

- Repository tidy-up before publication. The documentation lives only in the
  structured folders: the flat pages moved (requirements, known limits, licensing
  and asset provenance to `docs/reference/`, time and paced output to
  `docs/concepts/`, runtime compatibility to `docs/getting-started/`,
  troubleshooting and example worlds to `docs/how-to/`, validation and source
  packaging to `docs/contributing/`), and the redirect pages are gone. Each tool
  has one entry point: world and asset tools in `scripts/`, validation and release
  tools in `tools/` (`tools/release/package_release.py`,
  `tools/validation/score_moving_cars_*.py`, `probe_moving_cars_control.py`).
  The example tracker's measurement app is `example_apps/tracker/measurement_app.py`
  and its window is titled "EO Tracker". Unused helpers were removed.

- Swap test and analyser validation for the tracking debugger.
  `run_example.py --truth-stream` (implies `--debug-tracking`; off by default and
  never enabled by configuration alone) makes the scene Supervisor send each
  step's truth on a debug-only stream (`scene_truth`, EOT1 type 8, port 5716,
  `SceneTruthValues` in the telemetry codec seam, at most 1390 bytes per datagram)
  from a worker thread; the tower never opens it, and runs without the flag are
  unchanged. The new oracle tracker (`scripts/run_oracle_tracker.py`,
  `example_apps/oracle_tracker/`) turns it into perfect EOM2 measurements, or
  measurements with one injected fault (`--fault fov_deg=52`, `bias_px=8,-5`,
  `flip=x`, `extra_latency_ms=100`, `ff_units=rad`, `switch_target_at_s=T,ID`
  and more), and reaches the tower only as a tracker does.
  `analyze_tracking.py RUN_A --compare RUN_B` compares two runs (your tracker
  against the oracle, or two track controllers) in findings.json, the summary and
  a new report section with two charts, and names the side of the loop at fault.
  `tools/validation/validate_tracking_debugger.py` runs every fault through a
  real simulator and checks that the analysis names it: 15 of 15 cases pass.
  The analysis adds `metrics.input_health` (measurement coverage) and
  `metrics.outcome.settled_rms_px`, and `controller.reset_storm` no longer counts
  resets caused by operator mode changes or acquisitions.

- The tracking analysis also writes `tracking_analysis/report.html`: one
  self-contained page (no network, fonts or other files needed) with the
  verdict, the ranked findings with their evidence, the skipped checks and 22
  interactive charts by link of the loop (true error and its spectrum, tracker
  geometry, latency, timing and FOV honesty, association, feedforward, refusals,
  gyro and encoders against truth, controller output, terms, compensation,
  direction, call time and resets, motor response with the fitted model, the
  loop's frequency response and margins). Time charts zoom together; "Show in
  chart" jumps to a finding's chart and time window; light and dark themes.
  Series over 10 000 points are thinned for display (LTTB, peaks kept).
  `--no-html` skips it. Apache ECharts 6.1.0 is vendored in `third_party/echarts/`
  (npm integrity verified, hash-tested, Apache-2.0 notice in `NOTICE`).
  `findings.json` stays at schema 1 with new optional fields: `evidence.time_window_s`
  and the run's timing profile, duration, recording health and analysis version.
- `scripts/analyze_tracking.py RUN_DIR` analyses a `--debug-tracking` run
  against truth, link by link, and names the most likely cause: tracker geometry
  (implied FOV, axis scale, bias, sign, noise), identity (wrong target, switches),
  timing honesty (capture time and FOV claims checked exactly; stale simulator
  metadata is never blamed on the tracker), latency and lag, feedforward (units,
  scale, sign, lag, camera rotation left in), refusals, the simulator's gyro and
  encoders, the controller (direction, errors, call time, resets, latency
  compensation, saturation, deadband), the motors (delay, time constant, gain,
  saturation), the outcome (oscillation, steady offset, settling) and the
  predicted loop stability from the controller's `loop_model()`. It writes
  `RUN_DIR/tracking_analysis/` (`findings.json` with stable finding ids and
  evidence, `signals.csv`, `measurements.csv`, `summary.txt`), refuses
  incomplete recordings, and takes its tolerances from the new
  `config/tracking_analysis.json`; confidence comes from intervals, not
  thresholds. NumPy only. See `docs/how-to/debug-tracking.md`.
- Truth for the analysis: the scene writes `truth_targets.json` (each target's
  class and size, read from the real assets), `ground_truth_rows` and
  `ground_truth_complete` in `scene_summary.txt`, and each fleet target's
  pose-tracked readback next to its commanded pose. That readback proved the
  timing rule for city cars and pedestrians: their rows are offset 0 (the drone's
  readback at row k equals its commanded pose at row k−1 within the file's
  rounding). Traffic truth now covers every SUMO slot the SUMO interface can use
  (slots 0..maxVehicles-1, 10 in `moving_cars`) instead of slots 0..4; this costs
  about 0.7 ms at the render step of `moving_cars` with truth on.
- Track controllers: `loop_model()` has a validated contract (`pid` or `linear`)
  and the tower records it in the debug `run.json`; `run_example.py
  --track-controller module:Class --track-controller-settings JSON` selects a
  controller for one run.
- `tools/validation/run_tracking_smoke.py` runs the real-run smoke that actually
  tracks the drone (camera 3 aimed at its turn point, the headless operator
  station, then the analysis): a plain headless station acquires scenery in
  `single_drone`.
- `scripts/run_example.py --debug-tracking` records a tracking run for offline
  analysis: truth (`ground_truth.csv`) plus, under `operator/tracking_debug/`,
  every physics step's controller inputs, output, safety-layer setpoint and the
  controller's `DIAGNOSTIC_FIELDS` (`steps.csv`), every tracker packet with its
  outcome (`packets.csv`), each frame's FOV at capture and as sent in its
  metadata (`frames.csv`, `frame_metadata.csv`) and `run.json` with the
  configuration and recorder completeness. Off by default, at the cost of one
  `None` check per hook. Values are queued raw and formatted on writer threads
  (new package `eo_debug`); refresh the editable install. `ground_truth.csv` is
  written the same way, byte-identical to before, and city cars and pedestrians
  are read from Webots pose tracking (the same values, without a request per
  node and step), so plain `--truth` also does less work on the scene's
  simulation thread. The measured truth timing rule (a
  frame captured at step k shows the target pose of truth row k−1 and the tower
  poses of row k), the file formats and the performance evidence are in
  `docs/reference/tracking-debug.md`; `tools/validation/check_truth_alignment.py`
  re-measures the rule.
- The tower's track controller is now swappable. The code that turns tracker
  measurements into pan/tilt rates sits behind a base class,
  `eo_tracking.controller.TrackController`; select a subclass with
  `"controller": {"class": "module:Class", "settings": "<project-relative JSON>"}`
  in config/tracking_control.json, with no project file edits. The default
  (`"class": "pid"`, `eo_tracking.pid:TrackingPid`) produces bit-identical
  results to the previous PID, checked against golden outputs recorded before
  the change (exactly on Linux; within 1e-12 on Windows, whose maths library
  rounds some functions differently in the last bit). Its ten keys (`kp`, `ki`, `kd`, `integral_limit_rad_s`,
  `derivative_filter_s`, `feedforward_filter_s`, `max_rate_rad_s`,
  `max_acceleration_rad_s2`, `deadband_px`, `jacobian_min_determinant`) moved
  unchanged to the new config/controllers/pid.json; a leftover copy in
  tracking_control.json is refused. Run preflight now builds the controller, so
  bad settings or a bad class fail before Webots starts. A failing controller
  no longer crashes the tower: exceptions and non-finite, wrong-shape or
  out-of-envelope rates stop the tower, post a notice and count
  (`controller_errors`, `controller_output_refused`; `ValueError` keeps counting
  as `projection_unavailable`). OP1 status gains `controller` (the class as
  `module:Class`); `tracking_error_deg` and `pid_saturated` come from the
  controller's `status()` and are null when it reports none. The manual console
  shows the controller's class name in its ERROR row. Added the teaching example
  `eo_tracking.example_controller:ProportionalController`
  (config/controllers/example_proportional.json), the
  [track controller API](docs/reference/track-controller.md) and
  [custom controller guide](docs/how-to/custom-controller.md). The safety layer
  stays downstream of every controller.
- A short pacing interruption no longer stops all output for the rest of the
  run. Previously one stall over 250 ms (for example dragging a window on the
  desktop) made the output emitter stop releasing, so video and telemetry froze
  while OP1 status continued, and the scene went unpaced. Now the run is still
  marked invalidated (scene_summary/network_summary, refused by the scorers), but
  the scene pacer and the emitter re-anchor at the late release and continue:
  no catch-up burst, and the emitter discards any stale backlog and resumes with
  the newest batch. More than `interruption_recovery_limit` interruptions within
  `interruption_recovery_window_s` (5 within 60 s, new keys in
  config/simulation.yaml and config/pipeline.yaml) ends recovery as before.
  Headless validation runs use the same rule. A recovered interruption no longer
  raises an emitter error at shutdown; running out of recoveries still does.
- Removed rate mode: no tracker can drive the tower directly. Trackers send
  EOM2 measurements and may request zoom with EOT1 FOV; the tower's PID closes
  the track loop. The tracker port now always refuses EOT1 MOVE, CENTER and
  STOP (`wrong_profile`), and the base operator control accepts only FOV from
  trackers. Removed `run_example.py --tracker-input`, `EO_SCENE_INPUT_MODE`,
  `input_mode` in config/tracking_control.json (a leftover key is now refused)
  and the `tracker_input` field in run.json; `run_example_tracker.py
  --input-mode` and the example tracker's legacy rate app (app.py,
  visual_servo.py, command_sender.py, its calibration/event logs, gyro
  propagation helper and their tracker.yaml keys); `examples/control_client.py`
  rates/custom-rates modes and its `--mode` option; the ERAT half of
  `example_timestamped` (ELRF stays); `eo_net_command_client.py`
  move/sweep/center/stop (fov and inject-bad stay); the rate tutorial; and the
  unused standalone `controllers/eo_network_controller` entry point. The status
  profile line no longer names an input mode. The moving_cars control check now
  runs on measurements and covers the same properties. The internal
  motion-command and safety layer, OP1 manual control and authority are
  unchanged, and measurement-mode behaviour is unchanged. Older results produced
  in rate mode (for example the integrated comparison runs) need a commit
  before this change, such as `02b5289`, to reproduce.
- Added the sensor_geometry telemetry stream (EOT1 type 7, port 5715, every
  1 s from the first step): the tower's frame tree with joint axes, so clients
  never hard-code mounts. config/gimbal.yaml and config/sensors.yaml now own the
  tower structure: the launcher writes it into the run's world, preflight refuses
  a world that sets those fields, and the scene Supervisor stops a world whose
  geometry differs. Telemetry codecs gained an optional client-side
  `decode(datagram, channel)`; EOT1 decodes every type and TelemetryProtocolBase
  delegates to it, so a custom layout reaches clients that load network.protocol.
- Added the operator station example (scripts/run_operator_station.py): the
  manual console and the measurement tracker in one process. The terminal takes
  the console's keys plus tracker keys (Enter acquire, Backspace clear, [ ] box,
  Tab algorithm, 1/2/3 camera) and shows status; one window shows the selected
  camera with the acquisition box, tracked box, image-offset aim point and
  authority. The terminal also shows the latest laser-rangefinder range (port
  5712, decoded with network.protocol) with freshness and no-return/out-of-range states, and the window
  marks where the laser lands, computed from sensor_geometry, with a warning
  when it is outside the tracked box. The window accepts only STOP/quit. Each run writes
  station_events.csv and measurement_summary.json; --headless-seconds gives an
  unattended run that needs no display. Existing checkouts must re-run
  `python -m pip install -e ".[tracker]"` to pick up the new package.
- Added native Windows 10/11 x64 support alongside Ubuntu from one codebase.
  scripts/build.py replaces the shell build scripts and builds the bridge in each
  system's own format (eo_net_bridge.dll / libeo_net_bridge.so). Setup, launch,
  monitoring and clients route OS differences through eo_runtime.host. Windows
  CI covers the MSVC build and the tests. Ubuntu remains the timing-certification
  platform. On an installed Windows R2025a nightly, setup now finds the current
  UCRT64 layout (msys64\ucrt64\bin\webots.exe, falling back to mingw64) and
  configure/preflight pass. Windows webots.exe writes nothing to a file handle,
  so the launcher now copies its output pipe into webots.log. Paced single_drone
  and multi_drone runs then passed with complete received streams, and the
  manual console and example tracker worked interactively. The city ran with
  SUMO but below real time on the test workstation. Ctrl+C shutdown remains
  unverified on Windows.
- On Windows the manual console now reads Win32 console key events, so
  Shift+arrow reaches the fast nudge tier; `msvcrt` had dropped the modifier.
- Raised the common NumPy pin from 2.0.2 to 2.5.4, which has wheels for Python
  3.12 through 3.14.
- Preserved engineering lessons from the original workspace and restored declared
  world-asset checks before simulator launch, with offline-cache diagnostics.
- Reorganized shared eo_* packages under src/, kept stable Webots/public command
  entry points, and grouped scenario configuration under config/scenarios/.
- Packaged the existing manual console and optional OpenCV tracker as external
  example apps in one editable installation, with OpenCV remaining optional.
- Added operation-selected preflight and Git-independent clone/archive setup,
  normal validation and local authoring. Reviewed-source export remains separate
  and retains three individually named built-in worlds.
- Added complete-frame/metadata receiving, measurement/rate safety demonstrations,
  timestamp-preserving codec substitution/restoration, deterministic world
  authoring and configuration-ownership guides.
- Added task-based navigation, command and output guides, contribution and source
  review checklists, and a walkthrough checklist for a separate machine.
- Edited the guides and project notices for clearer, more natural language.

The default remains 8 ms / 25 fps. The 50 fps profile remains EXPERIMENTAL after
its failed long pacing gate. Tracker algorithms, physical/control/safety behavior
and existing device/frame contracts are unchanged by this repository/doc work.
Ground-truth tracking-error reporting is still deferred. See
[known limits](docs/reference/known-limits.md) and the
[release checklist](docs/contributing/release-validation.md) for outstanding validation.
