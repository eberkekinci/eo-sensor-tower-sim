# Run two towers on the vehicle

Use this to put a second tower on the vehicle: for example, the wide cameras on
one tower and the narrow camera on another, each tracking its own target. Every
tower is a complete copy of its type: its own motors, encoders, payload IMU,
LRF, safety layer, operator port and track controller. The vehicle IMU is shared.

Stop the simulator and every client before you edit configuration. Keep a copy
of `config/towers.yaml`, or restore it from git afterwards.

## 1. Replace the towers

Replace the `towers:` section of `config/towers.yaml` with the dual-tower
example:

```yaml
towers:
  tower_a:
    type: standard
    mount:
      parent: vehicle
      translation_m: [0.0, 0.24, 0.28]
      rotation_axis_angle: [0, 0, 1, 0.0]
    cameras: [cam1, cam2]
    port_block: 0
    overrides: {}
  tower_b:
    type: standard
    mount:
      parent: vehicle
      translation_m: [0.0, -0.24, 0.28]
      rotation_axis_angle: [0, 0, 1, 0.0]
    cameras: [cam3]
    port_block: 1
    overrides: {}
```

A layout has one to three towers, each carrying at least one of the three
catalog cameras ([change which cameras a tower carries](change-tower-cameras.md)).
The first tower must use port block 0. Every tower needs its own block.

The worlds don't change. The launcher adds a copy of the world's tower node for
every tower after the first (`DEF EO_SENSOR_TOWER_TOWER_B`), with the same
world-set fields.

## 2. What the second tower gets

A tower in port block *k* shifts each of its own ports by *k* ×
`network.port_block_step` (1000). Cameras keep their ports wherever they are
mounted. Each tower's port block also gets its own copy of the vehicle streams
`vehicle_imu` and `sensor_geometry`.

| | `tower_a` (block 0) | `tower_b` (block 1) |
|---|---|---|
| OP1 operator port | 5800 | 6800 |
| Tracker command port (EOM2, EOT1 FOV) | 5820 | 6820 |
| `payload_imu`, `lrf_range`, `pan_tilt_state`, `gimbal_state` | 5710, 5712, 5713, 5714 | 6710, 6712, 6713, 6714 |
| `vehicle_imu`, `sensor_geometry` (copies of the vehicle streams) | 5711, 5715 | 6711, 6715 |
| Device names | `pan_motor`, `cam1`, ... | `tower_b/pan_motor`, `tower_b/cam3`, ... |
| Frames in `sensor_geometry` | `tower_base`, `sensor_head`, `cam1`, ... | `tower_b/tower_base`, `tower_b/sensor_head`, `tower_b/cam3`, ... |

A copied tower's telemetry messages are the same as block 0's. The port tells
them apart. `vehicle_imu` is sent unchanged to every tower's block. Each
block's `sensor_geometry` carries that tower's tree: its own frames, the frames
that carry it (a stacked or riding tower's chain through the lower tower) and
`vehicle_imu`. Three towers' frames together don't fit one datagram.

Only the first tower's operator drives the wheels. OP1 `DRIVE` sent to another
tower is refused and names the first tower's port.

## 3. The placement check

Before launch, the run preflight refuses a layout where:

- two towers can run into each other. Pan covers the full turn and tilt its
  whole range, so the check uses each sensor head's full swept volume. At the
  same height, two standard towers need their pan axes about 0.47 m apart.
- a tower can hit the vehicle (the Pioneer 3-AT's collision shapes: body,
  deck, rings, antennas, wheels). A tower's base stands on the deck and may
  sit into it, as the shipped tower's does by 15 mm, but its top must stay
  above every vehicle part it meets; everything else must clear the vehicle.
- a camera at home (pan and tilt zero, its widest FOV) looks across the
  vehicle or another tower.

The vehicle checks apply to a single tower too. A tower whose pan axis is not
vertical cannot be modelled: alone, only its home views are checked; with other
towers it is refused.

The message names the parts and the distances. Move the towers apart or to
different heights (`mount.translation_m`).

## Stack a tower on another

A tower can stand on another tower instead of the vehicle. Set its
`mount.parent` to `<tower>/tower_base` for a tower listed before it. Its
translation and rotation are then in that tower's base frame. The base is fixed
to the vehicle, so the lower tower's pan and tilt never move the upper tower.

```yaml
towers:
  tower_a:
    type: standard
    mount:
      parent: vehicle
      translation_m: [0.0, 0.0, 0.28]
      rotation_axis_angle: [0, 0, 1, 0.0]
    cameras: [cam1, cam2]
    port_block: 0
    overrides: {}
  tower_b:
    type: standard
    mount:
      parent: tower_a/tower_base          # fixed on tower_a's base; tower_a's pan and tilt never move it
      translation_m: [0.0, 0.0, 0.70]     # in tower_a's base frame; clears tower_a's head sweep (0.65 minimum)
      rotation_axis_angle: [0, 0, 1, 0.0]
    cameras: [cam3]
    port_block: 1
    overrides: {}
```

The upper tower's base must clear everything the lower head sweeps: for two
standard towers, at least 0.65 m above the lower base. The placement check
refuses a lower stack. The launcher draws a bracket for the upper tower: a post
standing behind the lower tower, clear of its head, and an arm under the upper
base. The lower tower's cameras see the post only when they pan towards the
rear. The bracket is a solid aluminium bar Solid (2700 kg/m³, about 4.2 kg for
this example) with collision boxes; Webots merges its mass into the vehicle.
Its post is a mount like a tower base: it may stand in the deck.

In `sensor_geometry`, the upper base's parent is the lower tower's
`tower_base`, so the frames chain through it. Everything else is as for any
copied tower: its own prefix, port block, controller, results and clients.

## Ride a tower on another's sensor head

A tower can also ride on another tower's sensor head. Set its `mount.parent` to
`<tower>/sensor_head`. Its translation and rotation are then in that head's
frame. When the lower tower pans or tilts, the upper tower moves with it.

```yaml
towers:
  tower_a:
    type: standard
    mount:
      parent: vehicle
      translation_m: [0.0, 0.0, 0.28]
      rotation_axis_angle: [0, 0, 1, 0.0]
    cameras: [cam1, cam2]
    port_block: 0
    overrides: {}
  tower_b:
    type: standard
    mount:
      parent: tower_a/sensor_head         # rides tower_a's pan and tilt; its own joints move only on command
      translation_m: [-0.1, 0.0, 0.10]    # in tower_a's sensor-head frame: over its tilt axis, on a 3 cm spacer
      rotation_axis_angle: [0, 0, 1, 0.0]
    cameras: [cam3]
    port_block: 1
    overrides: {}
```

The upper tower's joints move only when its own operator or tracker commands
them. The simulator does not undo the lower tower's motion. To keep the upper
camera still while the lower tower turns +θ, a client commands the upper pan
−θ. Each tower's encoders report only its own joints. The upper payload gyro
measures how the upper head really turns, which includes the lower tower's
motion. In `sensor_geometry` the upper base's parent is the lower
`sensor_head`, so a client can chain the frames through both towers' joints.

The placement check tests the upper tower against the lower tower's base, mast
and pan body over the lower tilt range, and its own head sweep against the
lower head. A tower that rides a head cannot carry another tower, and a head
carries at most one tower. When the upper base is above the head, the launcher
draws a small aluminium spacer between them. It has collision boxes, and its
mass joins the lower tilt assembly.

The lower tower carries the upper tower's moving parts, so its tilt motor works
harder than with nothing on top.

## 4. Run the dual-drone example

```shell
python scripts/run_example.py dual_drone --duration 120 --quit --output outputs/dual_01
```

`dual_drone` has two targets: a nearby pass for the wide cameras and a distant,
slower pass for the narrow one. It also runs with the default single tower.

## 5. Connect a client to each tower

The operator station and the example tracker take `--tower` (without it, they
use the first tower). That tower's cameras, OP1 port, tracker port and tower
telemetry follow its port block.
`initial_selected_camera` must be a camera that tower carries, so give the
second station a copy of `tracker.yaml` with `initial_selected_camera: 3`:

```shell
python scripts/run_operator_station.py --output outputs/dual_01_station_a
python scripts/run_operator_station.py --tower tower_b --config my_tracker_cam3.yaml --output outputs/dual_01_station_b
```

Each station acquires and tracks with its own tower and receives
`sensor_geometry` on its tower's copy (5715 and 6715), so both draw the laser
mark from their tower's frames.

External trackers send EOM2 measurements to the tracker command port of the
tower that carries the measured camera.

## 6. Results

| | `tower_a` | `tower_b` |
|---|---|---|
| Operator summary, PID log | `operator/` | `operator/tower_b/` |
| `--debug-tracking` recording | `operator/tracking_debug/` | `operator/tower_b/tracking_debug/` |
| Ground truth, sensor head columns | `sensor_head_*` | `tower_b_sensor_head_*` |

`controller_steps.csv` keeps the summed command counts and adds
`tower_b_commands_polled`, `_accepted` and `_rejected`. In
`network_summary.txt`, the second tower's lines are marked `(tower_b)` or
`tower_b:`.

## Debug tools

- `scripts/analyze_tracking.py RUN_DIR --tower tower_b` analyses `tower_b`'s
  recording into `RUN_DIR/tracking_analysis_tower_b/`; `--all-towers` analyses
  each recorded tower.
- `scripts/run_oracle_tracker.py --camera 3` works on the tower that carries
  camera 3. With `--truth-stream`, each tower gets its own truth copy (tower_b:
  port 6716).
- `scripts/eo_net_monitor.py` listens to every tower's streams.
- The validation tools measure on the tower that carries the cameras they need,
  on that tower's ports: `run_tracking_smoke.py` (camera 3),
  `validate_tracking_debugger.py` and `probe_moving_cars_control.py` (camera 1),
  and `check_truth_alignment.py` (cameras 1 and 3, which must be on one tower;
  it checks that tower's truth columns and recording).
- `tools/validation/score_run_baseline.py --traces RUN_A RUN_B` compares every
  tower's recording (`steps`, `steps_tower_b`, ...).

## Limits

- Three cameras in total across all towers: the render budget (8 ms step,
  25 fps) is measured for three cameras
  ([change which cameras a tower carries](change-tower-cameras.md)). Camera IDs
  on the wire stay 1–3; gimbal state reports each camera's active FOV (NaN for
  a camera the tower does not carry).
- A riding tower: nothing in the simulator undoes the lower tower's motion; the
  lower tilt motor carries the upper tower's moving parts; and for the upper
  tracker the lower motion is a disturbance. With the lower tower panning 0–12°
  in 1° nudges five times a second, the oracle on cam3 settled to about 2 px RMS
  error (1.2 px with the lower tower still); the rest is the nudge rhythm, which
  the upper tower removes about three quarters of and the debugger reports as
  forced by the base.
- A tower's base and mast have no mass in the simulation (only its pan body
  and tilt assembly do), so a riding tower loads the lower tilt with its moving
  parts and its spacer, not with its base and mast.

Restore the shipped layout when you are done, for example with
`git checkout -- config/towers.yaml`.
