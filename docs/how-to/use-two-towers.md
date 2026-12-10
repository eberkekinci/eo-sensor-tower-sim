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
mounted, and the vehicle streams have one port each.

| | `tower_a` (block 0) | `tower_b` (block 1) |
|---|---|---|
| OP1 operator port | 5800 | 6800 |
| Tracker command port (EOM2, EOT1 FOV) | 5820 | 6820 |
| `payload_imu`, `lrf_range`, `pan_tilt_state`, `gimbal_state` | 5710, 5712, 5713, 5714 | 6710, 6712, 6713, 6714 |
| Device names | `pan_motor`, `cam1`, ... | `tower_b/pan_motor`, `tower_b/cam3`, ... |
| Frames in `sensor_geometry` | `tower_base`, `sensor_head`, `cam1`, ... | `tower_b/tower_base`, `tower_b/sensor_head`, `tower_b/cam3`, ... |

A copied tower's telemetry messages are the same as block 0's. The port tells
them apart. `vehicle_imu` (5711) and `sensor_geometry` (5715) are shared, and
the geometry message carries every tower's frames.

Only the first tower's operator drives the wheels. OP1 `DRIVE` sent to another
tower is refused and names the first tower's port.

## 3. The placement check

Before launch, the run preflight refuses a layout where:

- two towers can run into each other. Pan covers the full turn and tilt its
  whole range, so the check uses each sensor head's full swept volume. At the
  same height, two standard towers need their pan axes about 0.47 m apart.
- a camera at home (pan and tilt zero, its widest FOV) looks across another
  tower.

The message names the parts and the distances. Move the towers apart or to
different heights (`mount.translation_m`).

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

Each station acquires and tracks with its own tower. `sensor_geometry` has one
port (5715) for every tower, so only the station started first receives it.
The second station prints `sensor_geometry port 5715 in use by another client;
running without the laser mark` and carries on without the laser mark. A
station run on its own draws the laser mark from its tower's frames.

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
- `tools/validation/run_tracking_smoke.py` uses the tower that carries camera 3.

## Limits

- `check_truth_alignment.py`, `probe_moving_cars_control.py` and
  `validate_tracking_debugger.py` measure on the first tower and refuse a layout
  whose first tower lacks the cameras they need.
- `score_run_baseline.py --traces` compares the first tower's recording.

Stacked towers (a tower mounted on another tower) are not supported yet.

Restore the shipped layout when you are done, for example with
`git checkout -- config/towers.yaml`.
