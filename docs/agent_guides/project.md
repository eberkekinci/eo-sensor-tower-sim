# Project rules

Build a Webots test rig for external trackers. Do not develop appearance
tracking, autonomous target selection or camera handover. The owner-approved
example-app scope permits packaging the existing manual console and unchanged
OpenCV measurement tracker under example_apps, and the owner-approved operator
station that combines them without changing the tracker; keep tracker
dependencies optional. Trackers send measurements and may request zoom; they
never command motor rates. The owner approved removing the tracker's legacy
rate app (2026-11-21); its measurement app stays unchanged. Document
the shared eo_tracking contract and how users can build their own clients.
Read requirements.md,
architecture.md and the configuration before changing behavior.

Keep device names (fixed in port block 0; see the tower layout in
requirements.md), frames, wire semantics, joint physics, safety and timing
invariants. The owner approved renaming the cameras to cam1/cam2/cam3 and
making the tower a configurable type (2026-12-07). The default is 8 ms / 25 fps; 50 fps remains EXPERIMENTAL.
Use a minimum-commit-compatible R2025a simulator in fast mode with immutable-epoch wall pacing.
Simulation time is authoritative. Configuration owns tunable parameters.
Heavy conversion/network work stays on bounded workers that release the GIL.

Support Ubuntu and Windows from one codebase: scripts are Python only (never
add .sh/.bat/.ps1 twins), and OS differences go through `eo_runtime.host`.
Ubuntu remains the timing-certification platform.

Run the smallest affected tests, then a full-load integration check. Spatial
claims require a human GUI check: state a falsifiable prediction and exact
commands before inspection. Pause at each visually meaningful milestone.
Never stop processes you did not start or overwrite existing run outputs.
Do not use subagents or create/push a remote without explicit authorization.

Procedures: [new world](new_world.md), [new target](new_target.md),
[custom codec](custom_codec.md), and [release validation](validation.md).

Before revisiting timing, rendering, transforms or asset loading, read
[engineering lessons](../reference/engineering-lessons.md) and
[current handoff](current_state.md). Historical archives preserve evidence;
current requirements supersede their old paths, exact build pins and emitter policy.
