# Command reference

Use the source root and its `python`, after [installation](../getting-started/installation.md).
Prefix Python paths below with `python`. Each command accepts `--help`;
subcommands also accept it. No manual environment exports are required.
[Configuration](configuration.md) owns settings/endpoints; [protocols](protocols.md)
owns units, ports and application semantics. A successful send is not an ACK.

## Setup and checks

| Entry point | Arguments / defaults | Result |
|---|---|---|
| scripts/configure.py | --webots-home PATH; --webots-source PATH for offline ancestry; --check for offline receipt validation | Verify actual eligible runtime; setup writes .local/runtime.json and generated aircraft. Omitted home reuses an existing local receipt; first setup requires --webots-home. [Runtime](../getting-started/runtime-compatibility.md) |
| scripts/preflight.py | setup, build, check, run NAME, manual, tracker, station; --config PATH only for tracker and station; --timing-profile baseline_25fps or camera_50fps | Operation-specific prerequisites, no scene launch. NAME only belongs to run. Port checks are snapshots |
| scripts/check_world_assets.py | WORLD... (all non-hidden checkout worlds if omitted); --no-network; --cache-dir PATH; --webots-home PATH; --timeout seconds; --write-json NEW_FILE | Declared local/remote PROTO availability, no cache writes; exits 0 OK, 1 unavailable, 2 invalid request. [Asset check](../how-to/check-world-assets.md) |
| scripts/build.py | --jobs N (4, positive); --config Release (default), Debug or RelWithDebInfo; --skip-tests | Builds build/udp_rtp and build/eo_net_bridge with GCC (Ubuntu) or MSVC (Windows); the bridge is libeo_net_bridge.so or eo_net_bridge.dll; runs both native CTest suites |
| -m unittest discover -s tests -v | Normal suite | Git-independent source/runtime tests. Optional app modules skip without tracker extra; skips are not tracker validation |

## Simulator and apps

| Entry point | Arguments / defaults | Result / guide |
|---|---|---|
| scripts/run_example.py NAME | NAME matches worlds/NAME.wbt and config/scenarios/NAME.yaml; --duration seconds (1800, finite positive); --quit; --headless; --truth; --debug-tracking; --truth-stream (debug: also sends scene truth for the oracle tracker; implies --debug-tracking); --unpaced; --output NEW_DIR; --timing-profile baseline_25fps or camera_50fps; --track-controller pid or MODULE:CLASS with --track-controller-settings JSON (this run only) | Fast mode/project pacing; fresh ignored outputs, temporary sibling world. [First run](../getting-started/first-run.md), [controller choice](track-controller.md#selecting-a-controller) |
| scripts/analyze_tracking.py RUN_DIR | --target ID (the target followed most); --config PATH (config/tracking_analysis.json); --force (replace RUN_DIR/tracking_analysis); --no-html (skip report.html); --compare RUN_B (add a comparison with another run: tracker against the oracle, or controller against controller; nothing is written into RUN_B); --compare-target ID; --tower NAME (the first tower; writes RUN_DIR/tracking_analysis_NAME) or --all-towers | Offline; refuses incomplete recordings; writes findings.json, signals.csv, measurements.csv, summary.txt and report.html (self-contained, opens offline) and prints the summary; exits 2 when refused. [Debug tracking](../how-to/debug-tracking.md), [analysis](tracking-debug.md#analysis) |
| scripts/run_oracle_tracker.py | --camera 1..3 (1; the oracle works on the tower that carries it); --target ID (the only fleet target); --seconds N wall seconds after the first frame (60); --output NEW_DIR (use RUN_DIR/oracle for --compare); --fault NAME=VALUE (repeatable); --seed N (1); --timing-profile as run_example.py | Debug client: perfect EOM2 measurements from the --truth-stream run's truth, optionally with one fault; refuses if its receive ports are taken or no simulator data arrives within 15 s; writes oracle_run.json and oracle_measurements.csv. [Oracle tracker](../../example_apps/oracle_tracker/README.md), [faults](tracking-debug.md#oracle-tracker) |
| tools/validation/validate_tracking_debugger.py | --output DIR (new, or resumed); --cases A,B (all); --duration N (40); --cycle N (8); --no-reacquire; --seed N; --list | Validation matrix: per case its own simulator with --truth-stream, the oracle with one fault, OP1 re-acquisitions, the analysis and a pass/fail check; writes matrix.json and matrix.md; skips finished cases. Runs on the tower that carries camera 1 (its OP1 port and analysis). [Validation matrix](tracking-debug.md#validation-matrix) |
| tools/validation/run_tracking_smoke.py | --output NEW_DIR; --track-controller / --track-controller-settings as run_example.py | Own single_drone simulator, camera 3 aimed at the drone, headless operator station, then the analysis. Refuses if simulator or client ports are taken. [Debug tracking](../how-to/debug-tracking.md#real-run-smoke) |
| scripts/manual_console.py | --host / --port from config/operator.json (127.0.0.1:5800) | Interactive stdin TTY; OP1 status/control. Q sends STOP/exits, simulator remains independent. No separate app log. [Manual guide](../../example_apps/manual_control/README.md) |
| scripts/run_example_tracker.py | --config PATH (example_apps/tracker/config/tracker.yaml); --tracker csrt or kcf (otherwise config); --timing-profile as above; --output NEW_DIR; --headless-seconds N (0); --headless-idle; --tower NAME (the first tower; its tracker and payload IMU ports follow its port block) | Optional extra, same .venv; sends EOM2 measurements. Match rig timing profile. Headless smoke still needs graphics; idle requires positive headless-seconds. [Tracker guide](../tutorials/example-tracker.md) |
| scripts/run_operator_station.py | --config PATH (example_apps/tracker/config/tracker.yaml); --tracker csrt or kcf; --timing-profile as above; --output NEW_DIR; --headless-seconds N (0); --tower NAME (the first tower; its OP1, tracker, tower telemetry and sensor geometry ports follow its port block, [run two towers](../how-to/use-two-towers.md)) | Optional tracker extra; console and measurement tracker in one app, with the EOT1 LRF range in the status rows. Interactive stdin TTY for commands/status plus a video window; headless needs neither. Binds the tracker ports, LRF 5712 and sensor geometry 5715 (plus block × 1000); decodes them with network.protocol. Run alone, not beside the console or tracker. [Station guide](../../example_apps/operator_station/README.md) |

Simulator duration uses **simulation seconds**; choose multiples of 40 ms for
whole baseline camera periods. Without --quit, completed controllers finalize
and Webots pauses until you close it. Do not resume a completed run into its old
output. --headless suppresses the main view, not sensor rendering or graphics
requirements. --truth writes local poses, not tracking-error scores. --debug-tracking
adds truth plus the tower's per-step controller, packet and frame recording under
operator/tracking_debug/; scripts/analyze_tracking.py checks it against truth ([tracking debug](tracking-debug.md)). --unpaced
bypasses pacing/emitter/sender floors for capacity; it is not paced acceptance.
Trackers send measurements only; the track controller selected in
tracking_control.json turns them into rates. camera_50fps is always EXPERIMENTAL.

Default app/rig outputs are unique directories under the checkout's outputs/.
An explicit relative --output is relative to the caller's CWD; these launchers
refuse existing directories. App/rig lifetimes are separate. Use the
[first-run stop sequence](../getting-started/first-run.md#duration-pause-and-quit)
and leave unrelated endpoint owners running.

## Receive, control and author

| Entry point | Arguments / defaults | Result / guide |
|---|---|---|
| examples/receive_streams.py | --output NEW_DIR required; --expected-sim-duration integer seconds (8); --timeout wall seconds (40); --lrf-codec eot1 or elrf (eot1) | Baseline-only complete video/metadata/all telemetry checks, first matched image per camera, summary and sample CSV. Start before rig. [Receive](../tutorials/receive-streams.md) |
| examples/control_client.py | --output NEW_DIR required; --timeout wall seconds (65); --slow | Synthetic finite EOM2 measurement/refusal/authority/decay/STOP demo; slow stretches phases 3×. [Measurements](../tutorials/measurement-control.md) |
| examples/codec_fixture.py | prepare NEW_DIR or restore DESTINATION | Isolated editable source copy and checksum-verified config restoration; not a distributor exporter. [Codec walkthrough](../how-to/custom-codecs.md) |
| scripts/eo_net_monitor.py | --duration wall seconds (30); --interval seconds (5); --quiet; --csv FILE; --samples-csv FILE; --kernel-timestamps; --arrival-score-json FILE; --expected-sim-duration seconds | Every enabled non-video stream using default EOT1, every tower's (a further tower's as `tower_b/<stream>`). No video reconstruction. Arrival score requires kernel timestamps; expected counts are enforced in that score. [Recording/checking](../how-to/validate-and-record-a-run.md) |
| scripts/scaffold_world.py NAME | --with-controller optional | New world + grouped scenario, optional target-local hook. Refuses overwrites/collisions; common Supervisor owns poses. [Create a world](../tutorials/create-a-world.md) |
| scripts/check_scenario_run.py NAME RUN_DIR | --write-json NEW_FILE optional | Completed baseline --truth run against current scenario; exact acquisition/commanded path and queue/network/log checks. Does not receive video or score long pacing/tracking accuracy |

The monitor returns 0 when every enabled stream received data and any requested
arrival score passed. Without that score, 0 alone does not assert exact counts,
cadence or zero malformed packets; inspect CSV or use the focused receiver.
Monitor CSV/JSON files can overwrite existing paths. Use a fresh evidence parent.
The focused receiver/control clients refuse existing output directories.

### Tracker FOV sender

`scripts/eo_net_command_client.py [--reset-sequence] SUBCOMMAND` uses the configured
tracker endpoint and default EOT1 command codec. Trackers may request zoom but
never command motor rates: the tracker port refuses EOT1 MOVE, CENTER and STOP
(`wrong_profile`). FOV applies only under Tracker authority; select T in the
console first and observe status as in the [measurement tutorial](../tutorials/measurement-control.md).

| Subcommand | Options / defaults |
|---|---|
| fov | --camera 1,2,3 and --degrees required; 1/2 accept configured presets; a fixed camera (Camera 3 as shipped) or one the tower does not carry is refused |
| inject-bad | --count repetitions (1); deliberately sends malformed datagrams, one EOT1 MOVE/CENTER/STOP each (refused as wrong_profile) and invalid FOV requests; inspect refusal counters |

The sender persists sequence in the system temporary folder (`/tmp` on Ubuntu, `%TEMP%` on Windows) per checkout **name**. Coordinate one writer;
--reset-sequence is correct only after rig restart. CLI exit 0 reports sending,
not acceptance. Finish with independent OP1 STOP (console Space then Q) for
tower/wheels and Manual authority.

## Native receiver and maintainer entry points

`build/udp_rtp/rtp4175_receiver --help` describes lower-level reconstruction.
Use matching --sdp-in FILE or explicit --port, --width 640 --height 512 --fps 25
--payload-type 96; its generic defaults are **640×480 / 30 fps**. --bind IPV4,
--socket-buffer BYTES, --count N, --duration seconds and --raw-out FILE are
available. Raw output truncates its destination; choose a new file. It has no
sidecar join or source-time index. See [native usage](../../external/udp_rtp/USAGE.md)
and [complete-frame tutorial](../tutorials/receive-streams.md); do not enable
--verify-pattern on real camera images.

| Maintainer operation | Arguments / outputs |
|---|---|
| tools/validation/probe_moving_cars_control.py | NEW_OUTPUT, --timeout wall seconds (50); owns gimbal telemetry and Camera 1 metadata, sends OP1, EOM2 measurements and one EOT1 FOV; probes the tower that carries camera 1, on its port block. [Control regression](../contributing/validation.md#control-regression) |
| tools/validation/score_moving_cars_control.py | RUN_DIR PROBE_DIR; writes control_score.json in run directory |
| tools/validation/score_moving_cars_pacing.py | RUN_DIR; writes pacing_score.json, requires sibling arrival_score.json and complete baseline city 120/600/1800 s evidence. [Gates](../contributing/validation.md#capacity-and-paced-gates) |
| tools/validation/check_example_tracker.py | --output NEW_DIR required; --client-seconds (8); serial two-client reconnect smoke; [tracker walkthrough](../tutorials/example-tracker.md) |
| tools/release/package_release.py | --check or --output NEW.tar.gz; --prefix simple directory name (eo-sensor-tower-sim); adjacent inventory JSON. Requires own Git root. [Source review](../contributing/source-packaging.md) |
| scripts/build_animated_mavic.py | --source PATH, otherwise normal checksum-pinned Webots cache entry; regenerates protos/generated/AnimatedMavic.proto. Normal users use configure |
| scripts/compute_viewpoint.py | --position X Y Z required; --target X Y Z or --decode AX AY AZ ANGLE; --field-of-view vertical radians (π/4). Computes/decodes main Viewpoint only |
| scripts/generate_timing_profile_world.py | --profile NAME and --output PATH required; --source PATH (worlds/multi_drone.wbt). Writes timing overlay; normal launcher handles temporary relative paths safely |

Check probe/helper help before use. Scorers and low-level generation tools can
replace reports/files; they are not all protected like launch outputs.
Maintainer/export checks are explicitly separate from normal tests.

## Exit status and interpretation

Argument/preflight/configuration/scaffold/export errors normally exit 2 with a
diagnostic. Focused receiver/control/scenario checkers return 1 for failed checks
and 0 for checks passing; unexpected I/O/runtime exceptions may be nonzero instead.
Build failures are nonzero. Scorers return 0 PASS, 1 FAIL, 2 unreadable/invalid input.
The launcher returns the Webots process status: **Webots exit 0 can coexist with
a failed controller**. Require logs, final duration, complete streams and clean
summaries as explained in [recording/checking](../how-to/validate-and-record-a-run.md).
Interrupted outputs are partial evidence, never a completed pass.
