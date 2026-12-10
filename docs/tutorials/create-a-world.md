# Create and edit a deterministic world

Complete [installation](../getting-started/installation.md), including the editable
`.venv`, eligible Webots, generated aircraft and native build. Base installation
is sufficient; OpenCV and SUMO are unnecessary for this tutorial. Use the source
root as CWD and `python` in **every terminal**. Run one simulator at a
time; close only clients you own that bind the [receiver ports](../reference/protocols.md).
No environment exports, Git initialization or controller copies are required.

## Create my_example

In Terminal 1:

```shell
python scripts/scaffold_world.py my_example
python scripts/preflight.py run my_example
python -m unittest discover -s tests -v
```

Creation prints `worlds/my_example.wbt` and `config/scenarios/my_example.yaml`.
It refuses an existing destination or legacy `config/my_example.yaml`; preserve
that work and use another clean checkout to follow this tutorial exactly. Do not
delete someone's world to make the command succeed. Normal tests accept local
worlds in both a clone and a Git-free source archive. Passing them does not
add the world to the distribution: [contribution review](../../CONTRIBUTING.md)
is a separate deliberate operation. Repeating scaffold must refuse overwrite.

The world uses common `eo_tower_controller`, `eo_scene_supervisor`, `target_idle`,
`EoSensorTower` and `EoVehicleImu`; retain their names. The tower's `towerName`
must match a tower in config/towers.yaml (`tower_a` by default). `--example=my_example` belongs to the
vehicle and `--scenario=my_example` to the Supervisor. Both carry the same timing
profile. Do not rename the fixed `PIONEER_3AT`, `EO_SENSOR_TOWER`, `EO_VEHICLE_IMU`, `SUPERVISOR`
DEFs or any tower device. The scaffold target DEF is `TARGET_MY_EXAMPLE`.

## Edit the target path

Before editing, copy the two new files to an unused ignored backup directory:

```shell
mkdir outputs/authoring_backups_01
cp worlds/my_example.wbt outputs/authoring_backups_01/my_example.original.wbt
cp config/scenarios/my_example.yaml outputs/authoring_backups_01/my_example.original.yaml
```

These commands are the same in bash and PowerShell. If `mkdir` reports that the
directory exists, choose a new suffix so earlier backups are never overwritten.
Replace the fleet entry in `config/scenarios/my_example.yaml` with:

```yaml
  fleet:
    - id: target_placeholder
      def: TARGET_MY_EXAMPLE
      description: "Eight-metre level pass, four seconds per leg."
      motion:
        mode: linear_pass
        start_m: [18.0, -4.0, 3.0]
        end_m: [18.0, 4.0, 3.0]
        speed_m_s: 2.0
        dwell_s: 1.0
```

Keep `air_targets.schema_version` and its `defaults` unchanged. In
`worlds/my_example.wbt`, match the target's initial `translation` to `18 -4 3`.
The Supervisor sets its pose at t=0 before stepping, but matching the world
makes the paused initial scene honest. The world rotation is only an initial
pose: path-derived attitude replaces it. These targets must be top-level nodes;
the path coordinates are world ENU metres, not parent-local offsets.

This is an eased repeating shuttle. Leg time = length / **average** speed = 4 s;
smoothstep `s=3f²−2f³` gives zero endpoint speed and peak 3 m/s. It holds one
second, returns in four seconds, holds one second, then repeats every ten
seconds. Independent hand checks: t=0 → (18,-4,3), t=2 → (18,0,3),
t=4..5 → (18,4,3), t=7 → (18,0,3), t=9..10 → (18,-4,3).
No aircraft physics or tracker controls determine this path.

## Load, observe and record

In Terminal 2 start the complete-frame/metadata/all-telemetry receiver first:

```shell
python examples/receive_streams.py --expected-sim-duration 12 --timeout 75 --output outputs/my_example_receive_01
```

Wait for `READY`. In Terminal 1:

```shell
python scripts/preflight.py run my_example
python scripts/run_example.py my_example --duration 12 --quit --truth --output outputs/my_example_run_01
```

Webots opens in fast mode with project wall pacing. Before looking, the
prediction is: one aircraft stays above the floor at a constant height, crosses
from vehicle-right (world −Y) to vehicle-left (+Y) in four simulation seconds,
waits one second, reverses and returns; its blades animate. The camera-1 view
at centered head sees right-to-left motion at constant image height. The narrower
cameras can lose the target near endpoints; this is not a handover failure.
Falling, a climb/dive, a diagonal or orbit, reversed pass direction, frozen
blades, a detached tower or camera 1 pointing at the sky at zero indicates a
setup problem.

Inspect the main view and the vehicle's cam1 device overlay (select the
vehicle; enable the camera device view if hidden). Use Webots simulation time,
not your wall stopwatch. The finite run closes at 12 s. If you miss it, choose
new `_02` output paths and repeat the launch; do not resume a completed run.
Have someone confirm these observations in Webots **before relying on spatial
truth** or using this placement as the basis for another change. Earlier joint
and frame checks still apply to parts you have not changed. Terminal 2 must
finish with every check true: 300 complete,
matched frames per camera, 300 metadata/LRF and 1,500 samples for each 125 Hz
stream, exact timestamp/sequence progression and zero loss/decode/join errors.

After both exit:

```shell
python scripts/check_scenario_run.py my_example outputs/my_example_run_01 --write-json outputs/my_example_check_01.json
```

Require exit 0 and all `checks` true. This verifies the 0..12 s / 8 ms truth
grid, configured target positions within CSV rounding, vehicle/head finite
readbacks, exact acquisition counts, bounded empty queues, clean emitter/network
shutdown, no warnings and no pacing invalidation. It compares the **current**
scenario to the run; save your edited YAML alongside evidence before further
edits. It is not a long pacing gate, independent dynamics check or tracking-error
score; for tracking error use the [tracking analyser](../how-to/debug-tracking.md).

Files under the run directory: `ground_truth.csv`, `scene_summary.txt`,
`pacing.csv`, `run.json`, `webots.log`, and `operator/{queue_stats.csv,
network_summary.txt,operator_summary.json,controller_steps.csv,diagnostics.csv}`.
The receiver directory has `summary.json`, decoded `samples.csv`, and the first
matched `camera1/2/3.yuyv` plus JSON sidecar. [Truth meanings](#truth-fields)
and [packet meanings](../reference/protocols.md) distinguish these outputs.

## Repeat an edit and validate again

With the rig stopped, set `speed_m_s: 1.0` in the same YAML. No world edit is
needed: endpoints did not change. Repeat preflight, normal suite, receiver and
12 s launch using fresh `_02` output names, then run the checker against `_02`.
Prediction: first center crossing is at t=4, arrival at the left endpoint t=8,
hold until t=9, then return. If the first crossing is still at t=2, the new
speed has not taken effect. Have someone confirm the slower pass in Webots. All sensor counts
remain identical. Restore the original bytes from your own backups after safe
shutdown, or keep the customized local world; never hide an exporter refusal.

For early stop, Space STOP then Q in an owned manual console if one is running,
and Ctrl+C in Terminal 1 to close its owned Webots. Ctrl+C stops the receiver.
Keep interrupted outputs as failed/partial evidence and retry with a new name.
After a completed `--quit` no simulator needs killing. Restore config only after
processes exit. See [first-run lifecycle](../getting-started/first-run.md).

## Targets, poses and scene ownership

Exactly one root is supported per scenario: `air_targets` (aircraft) or
`ground_targets` (ground_vehicle), schema_version 1, nonempty fleet. Each entry
has a unique nonempty `id` (truth-column prefix), unique `def` matching exactly
one world node, optional description and validated motion. Prefer snake_case IDs
and uppercase Webots DEF identifiers; do not put punctuation in column prefixes.
Mixed aircraft/ground fleets are not implemented. SUMO cars/pedestrians are a
separate stock-city facility, not ground_shuttle fleet members.

The Supervisor owns fleet translation/rotation and resets residual physics each
step. Aircraft must expose AnimatedMavic's four blade rotation fields. Ground
targets need exposed translation/rotation on a top-level Solid or Robot; put the
model's visual-origin offset in a child Pose. Their heading follows the outbound
track and stays fixed on return (they reverse rather than turning around).
`--with-controller` creates an optional target-local hook for bounded visual or
device work only; it must not compete over poses. Stock pedestrians own their gait
and path through their stock controller; SUMO owns traffic. The shared Supervisor
observes their first five car/six pedestrian poses when present.

| Motion | Required parameters / defaults and restrictions |
|---|---|
| linear_pass | start_m, end_m finite vec3 metres, distinct; speed_m_s >0 average; dwell_s ≥0, default 0; smoothstep return cycle |
| orbit | center_m finite vec3 m; radius_m, altitude_m, speed_m_s >0; altitude adds to center.z; direction cw/ccw default ccw; phase_deg finite default 0; uniform angle speed/radius |
| weave | linear_pass keys plus lateral_amplitude_m, vertical_amplitude_m ≥0 and lateral_period_s, vertical_period_s >0; envelope 4f(1−f), lateral horizontal normal to track, global simulation-time sinusoids |
| dive_run | distinct perch_m/pullout_m vec3 m, both z>0 and pullout below perch; dive_speed_m_s/egress_speed_m_s >0 average; hold_perch_s/hold_pullout_s ≥0 default 0; smoothstep legs |
| hover | position_m finite vec3 m; bob_amplitude_m ≥0 default 0; bob_period_s >0 default 1; z += amplitude sin(2πt/period) |
| ground_shuttle | ground_targets only; linear_pass keys; equal nonnegative z, nonzero horizontal travel; fixed outbound heading, no pitch/bank |

No randomness is used by these analytic paths. A simulation.random_seed edit does
not change them. Stock traffic alone uses traffic.seed. Aircraft attitude derives
from central differences at defaults.attitude_diff_dt_s (0.001 s), with bank/pitch
limits (75° each, >0..90°), authority fading below attitude_min_airspeed_m_s
(2.5, >0). defaults.duration_s (>0; scaffold 300) is only a fallback: the launcher
always supplies --duration (default 1800); direct GUI opens also have customData.
No generic initial-rotation YAML key exists. Use Webots parent-to-child translation
(metres) and axis-angle rotation (unit axis, radians) in the world. Yaw is +Z,
pitch +Y points down, bank +X; aircraft compose Rz·Ry·Rx. The loader permits finite
aircraft coordinates below the ground in several modes: validation is not terrain
clearance. Check swept volume, collisions, occlusion and camera coverage yourself.

## Tower, cameras and scene dependencies

Place the vehicle with its world translation/rotation; the tower is in its
extensionSlot, so it moves rigidly with the vehicle. Move the vehicle to place
the entire rig. Camera +X looks forward; image right is −Y and down −Z. Camera
mount translations in sensors.yaml are local to sensor_head. That head's extra
0.10 m translation is already in the chain: never add it to cam1MountTranslation.
The vehicle IMU YAML's vehicle-relative z=0.34 equals tower z=0.28 + local PROTO
z=0.06, not 0.28+0.34. See [frames](../reference/frames-and-units.md) and
[configuration mirrors](../reference/configuration.md). The launcher writes the
tower and camera mounts from YAML into the world it runs; a world opened directly
keeps the PROTO defaults, and the Supervisor stops it. The vehicle placement is
the world's own. A world holds only the first tower's node: the launcher adds
every further tower (inside the lower node's `headSlot` for a riding tower), so
never add copies yourself ([run two towers](../how-to/use-two-towers.md)).

For a new placement, predict the visible direction/zero/occlusion before opening
Webots; confirm in each affected camera/LRF view and main view. Use
`python scripts/compute_viewpoint.py --position -16 -11 7 --target 10 0 2`
to compute a **main Viewpoint** axis-angle; it does not aim sensor cameras. Changing
Viewpoint does not change sensor fields. New mounts/physics need matching world
or PROTO edits and affected boresight/physics/control/timing validation.

The floor, lighting and stock EXTERNPROTO references must resolve. Aircraft need
the generated asset from configure and target_idle; the rig needs its four
Pioneer wheel motors, tower devices, fixed DEFs and synchronized Supervisor.
The launcher makes a hidden temporary sibling world to preserve relative PROTO
paths and overlays only timing and declared city settings. Do not save it over
your authored source. For the stock city, follow [copy a city](../how-to/copy-a-city.md);
do not copy controllers or assume renaming a file updates its arguments.

## Truth fields

`--truth` writes local data only, including t=0 then every simulation step.
vehicle/sensor_head xyz and row-major r0c0..r2c2 are actual Supervisor world pose
readbacks, in metres and dimensionless orientation matrices. Target xyz,
yaw/pitch/bank degrees and speed_m_s are the analytic poses/derivatives the
Supervisor **commands at that timestamp**, not independently measured flight
dynamics. `<id>_slant_range_m` currently means distance from world origin to the
commanded target, not from moving vehicle/head and not LRF or tracking error.
Retain that existing column meaning. `<id>_readback_*` (position and r0c0..r2c2)
is each fleet target's pose-tracked readback, the pose Webots reports after the
step. City xyz/yaw are pose-tracked readbacks of SUMO slots 0..maxVehicles-1
(the world's SumoInterface; Webots' SUMO interface never moves higher slots) and
pedestrians 0..5. A free car slot is parked at x = 10000 m; filter it before
interpreting active motion. Six-decimal positions have up to 0.5 micrometre
rounding; truth has no independent wire sequence.

Which truth row a camera frame shows is the measured
[truth timing rule](../reference/tracking-debug.md#truth-timing-rule): commanded
target rows lag one step, readbacks (vehicle, sensor head, cars, pedestrians) do
not. With truth on, the scene also writes `truth_targets.json` (each target's
size) and adds `ground_truth_rows` and `ground_truth_complete` to
`scene_summary.txt`; see [tracking debug](../reference/tracking-debug.md#truth-files).
