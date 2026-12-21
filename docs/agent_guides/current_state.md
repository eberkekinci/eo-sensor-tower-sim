# Current state

Read [project rules](project.md), [requirements](../reference/requirements.md)
and [engineering lessons](../reference/engineering-lessons.md) before changing
behavior. The [changelog](../../CHANGELOG.md) records what each change did; this
page is the short version.

## What exists

- Trackers send EOM2 measurements and may request zoom with EOT1 FOV; the
  tracker port refuses EOT1 MOVE, CENTER and STOP (rate mode is removed). The
  internal motion-command/safety layer and OP1 manual authority are unchanged.
  A short pacing interruption invalidates the run but recovers (more than 5
  within 60 s ends recovery).
- The track controller is swappable (`eo_tracking.controller.TrackController`,
  selected by the `controller` block of tracking_control.json; the PID is the
  default and its keys live in config/controllers/pid.json). Controller faults
  stop the tower without crashing it.
- Tracking debugger: `run_example.py --debug-tracking` records truth and
  per-step controller, packet and frame data; `scripts/analyze_tracking.py`
  checks every link of the loop against truth and writes a self-contained
  report (vendored Apache ECharts in third_party/echarts/). Also: the debug-only
  truth stream (`--truth-stream`, EOT1 type 8), the oracle tracker
  (`scripts/run_oracle_tracker.py`), compare mode and the validation matrix
  (`tools/validation/validate_tracking_debugger.py`). See
  [debug tracking](../how-to/debug-tracking.md) and
  [tracking debug reference](../reference/tracking-debug.md).
- Configurable towers (config/towers.yaml): tower types with 1–3 camera slots
  from the camera catalog in sensors.yaml, up to three towers per vehicle, each
  with its own device and frame prefix, port block, safety, operator, track
  controller and results directory. Towers may stand on the vehicle, on a fixed
  bracket on another tower's base, or ride another tower's sensor head. The
  placement check refuses towers that can meet each other, the vehicle or a
  camera's home view. Every consumer follows the configured camera set. EOT1 is
  version 2 (gimbal state reports camera 3's active FOV; camera 3 zooms).

## Runtime and timing

The runtime is the official Webots R2027a release; setup checks the release
name. Worlds keep their `#VRML_SIM R2025a` headers and pinned stock-asset URLs
on purpose: R2027a opens them without warnings and the assets are identical.
Camera images are darker than on R2025a (Webots PBR lighting fix); physics and
control traces are bit-identical and pacing is the same.

Keep the supported 8 ms / 25 fps default, simultaneous cameras, physics-driven
gimbal, the authority/safety behavior and existing GUI approvals. The 50 fps
profile remains EXPERIMENTAL. The paced emitter and final sender spacing are
active in the baseline. New spatial changes require their own predicted GUI
observation and confirmation; unchanged approvals need no replay.

## Open items

- Windows: setup is CI-verified on R2027a; no world has been launched on
  Windows with R2027a. See [known limits](../reference/known-limits.md).
- The [release-validation walkthrough](../contributing/release-validation.md)
  still needs a run on an independent graphics-capable machine.
- Do not change repository visibility, tag a release or push without
  authorization for that operation.
