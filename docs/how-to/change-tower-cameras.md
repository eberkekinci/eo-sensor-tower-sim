# Change which cameras a tower carries

Use this to run the tower with one, two or three of the catalog cameras, to make
a monochrome camera stream colour, or to give a camera new zoom presets. Every
part of the system follows the change: the world built for the run, the
streams, the run checker, the example clients and the tracking debugger.

Stop the simulator and every client before you edit configuration. Keep a copy
of the files you change, or restore them from git afterwards.

## The camera catalog

`config/sensors.yaml` lists three catalog cameras. Each has a fixed wire ID and
must be named after it:

| Camera | ID | Shipped output | Shipped FOV | Zoomable |
|---|---|---|---|---|
| `cam1` | 1 | colour (`rgb`) | presets 60/70/80°, default 70° | yes |
| `cam2` | 2 | monochrome (`grayscale_app_level`) | presets 30/40/50°, default 40° | yes |
| `cam3` | 3 | monochrome (`grayscale_app_level`) | presets 6/8/10°, default 8° | yes |

A camera keeps its ID, SSRC and video and metadata ports wherever it is mounted.
Any camera may be zoomable or fixed: gimbal state reports the active FOV of all
three (EOT1 version 2). A fixed camera sets `fov_commandable: false` and gives one
`fixed` FOV instead of `presets` and `default`.

## 1. Choose the cameras

In `config/towers.yaml`, list one to three catalog cameras under the tower:

```yaml
towers:
  tower_a:
    cameras: [cam3]          # the narrow camera alone
```

A camera on no tower is not rendered and has no stream. Its ID is refused like
an unknown one: an FOV command or tracker measurement naming it is rejected
with "is not on this tower", and the operator console refuses zoom on it. In
gimbal state, the FOV slot of an absent camera reads NaN.

## 2. Change a camera's colour

Set the camera's `output` in `config/sensors.yaml`:

```yaml
cameras:
  cam2:
    output: "rgb"            # colour; "grayscale_app_level" streams monochrome
```

`output` sets the wire format, the metadata pixel code (1 colour, 2 monochrome)
and how the example clients decode the frames. You don't need to change
`config/network.yaml`. If you have set a `source_format` there, it must agree
with `output`, or startup refuses it and names both settings.

## 3. Change a camera's zoom presets

Edit `fov_horizontal_deg` for a zoomable camera. The envelope must contain every
preset, and the default must be one of them:

```yaml
cameras:
  cam1:
    fov_horizontal_deg:
      presets: [45, 65, 85]
      default: 65
      min: 40
      max: 90
```

The launcher writes the default and the envelope into the run's world. Operator
console zoom (`+`/`-`) steps through the presets, from the nearest one to the
current FOV.

## 4. Point the clients at a carried camera

The example tracker and the operator station start on
`tracker.ui.initial_selected_camera` in `example_apps/tracker/config/tracker.yaml`.
That camera must be on the tower, or they refuse to start and name the cameras
the tower carries. Set it, for example, to `3` for a cam3-only tower. Keys `1`,
`2` and `3` in the station select only carried cameras.

## 5. Run and check

```shell
python scripts/run_example.py single_drone --duration 60 --quit --output outputs/cameras_01
python scripts/eo_net_monitor.py --duration 20
```

The monitor listens only to the carried cameras' metadata. Then run the
[operator station](../../example_apps/operator_station/README.md) on the
selected camera. A recording made with `--debug-tracking` analyses as usual
([debug tracking](debug-tracking.md)).

Some validation tools need particular cameras. Each tool measures on the tower
that carries them, and refuses clearly when no tower does (cameras 1 and 3 must
share a tower for `check_truth_alignment.py`):

| Tool | Needs |
|---|---|
| `tools/validation/run_tracking_smoke.py` | cam3 |
| `tools/validation/check_truth_alignment.py` | cam1 and cam3 |
| `tools/validation/validate_tracking_debugger.py` | cam1 |
| `tools/validation/probe_moving_cars_control.py` | cam1 |
| `examples/control_client.py` | cam1 and cam2 |

## Limits

- At most three cameras in total, one to three per tower. The 8 ms / 25 fps
  timing profile is validated with three 640×512 renders, and the wire carries
  camera IDs 1–3.
- Resolution is fixed at 640×512.
- Up to three towers ([run two towers](use-two-towers.md)), on the vehicle,
  fixed on another tower's base or riding another tower's sensor head.

Restore the shipped files when you are done, for example with
`git checkout -- config/towers.yaml config/sensors.yaml`.
