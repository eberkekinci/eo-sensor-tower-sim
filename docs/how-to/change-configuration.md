# Change configuration and prove application

Complete [installation](../getting-started/installation.md) and the first
[my_example authoring run](../tutorials/create-a-world.md). Use the same source
root and `python` in both terminals. Stop owned rig/clients first.
These are isolated local trials; leave built-in worlds unchanged. Read the
[ownership reference](../reference/configuration.md) before assuming YAML controls
a Webots field. No rebuild is needed for these data/world edits; restart the rig.

## A setting applied from YAML

Back up exact files into a **new**, ignored directory:

```shell
mkdir outputs/config_backup_01
cp config/sensors.yaml outputs/config_backup_01/sensors.yaml
cp worlds/my_example.wbt outputs/config_backup_01/my_example.wbt
```

In config/sensors.yaml change only cameras.cam1.fov_horizontal_deg.default
from 70 to 60. Keep presets [60,70,80] and envelope [50,90]. This is a supported
configured preset within the Camera's actual Zoom bounds. discovery sets it at
startup; no PROTO edit or native build is necessary. It does not alter the other
two cameras or the 25 fps cadence. Restart, rather than editing a running rig:

Terminal 2:

```shell
python examples/receive_streams.py --expected-sim-duration 12 --timeout 75 --output outputs/config_receive_01
```

After READY, Terminal 1:

```shell
python scripts/preflight.py run my_example
python scripts/run_example.py my_example --duration 12 --quit --truth --output outputs/config_run_01
```

Prediction before inspection: the same path occupies a wider fraction of the
cam1 overlay, approximately tan(35°)/tan(30°)=1.21 times its original image
size/displacement. The main 3D Viewpoint does not zoom, and Cameras 2/3 keep their
previous views. No cam1 change, zooming every camera or changing target motion
indicates that the setting did not apply as expected. In the scene tree, expand
the tower's PROTO internals
to inspect Camera fieldOfView: after startup it is approximately 1.04719755 rad
(60°), even though the reusable PROTO default is 70°. Have someone check the
camera view before relying on the changed optics. Do not run the optional
tracker simultaneously with the receiver: they own the same ports.

After completion:

```shell
python scripts/check_scenario_run.py my_example outputs/config_run_01 --write-json outputs/config_check_01.json
python -c 'import json,math; d=json.load(open("outputs/config_receive_01/camera1.json")); print(math.degrees(d["active_fov_rad"]))'
```

Expect all checks true, 60° in matched metadata, 300 complete frames per camera
and unchanged exact telemetry cadence/counts. The camera startup check also
read getFov after setFov. This is an affected-camera/scene smoke, not a new long
performance/boresight certification; rerun those gates for a retained change.
FOV metadata remains a worker-time registry read, not a capture-time snapshot.

## If two separate views are hard to compare

Use the existing fixed coloured FOV posts in single_drone for a same-view check.
Keep the trial YAML default at 60°. With all earlier processes stopped, Terminal 1:

```shell
python scripts/run_example.py single_drone --duration 60 --quit --truth --output outputs/config_ruler_01
```

Terminal 2:

```shell
python scripts/manual_console.py
```

Once connected, press **1** to select Camera 1, then **-** twice to request 80°.
Wait for actual FOV 80° in status. Press **+** once for 70°, wait, then **+** again
for 60°. Repeat slowly in this same camera overlay. The outer green posts should
be visible at 80° and leave the view at 60°; the white/yellow posts should spread
apart as the view narrows. Cameras 2/3 and the main Viewpoint must not zoom.
Posts failing to spread/clip, or a different view changing, refute the comparison.
These are existing runtime preset commands, separate from the YAML startup
application already measured above. No physical head movement is needed.
Finish with Space then Q in the console; the finite rig closes at 60 s. Keep
this output separate and restore the original YAML using the steps below.

## A field requiring a Webots mirror

With processes stopped, add `cam1MinFovRad 0.8901179185171081` (51° in radians)
to the EoSensorTower instance in worlds/my_example.wbt. Keep YAML min at 50 for
one deliberately failing trial. Preflight validates YAML and declarations, but
does not instantiate devices; launch will fail discovery because actual [51,90]
does not contain configured [50,90]. To avoid a waiting Supervisor, use:

```shell
timeout --signal=INT --kill-after=10s 30s python scripts/run_example.py my_example --headless --duration 4 --quit --output outputs/mirror_rejected_01
```

Expect `node FOV bounds ... do not contain the configured envelope` in that
run's webots.log. A timeout/nonzero exit or missing summaries is expected here, **not**
a successful validation run. Webots can also exit 0 after a controller has failed;
that exit code alone is not success. Require the explicit discovery refusal and
absence of normal sensor/network completion. Preserve it. The timeout signals only its owned
launcher; never kill a process by port/name. This intentionally broken mirror
does not change published defaults.

Now set cameras.cam1.fov_horizontal_deg.min to 51 in YAML. Presets/default
60/70/80 still fit. Repeat receiver/run/check above using new `_02` outputs.
Expected: successful discovery, 60° active FOV and same healthy sensor evidence.
The actual Camera Zoom minFieldOfView is 0.8901179185171081 rad. This proves the
required mirror was applied in Webots; a YAML-only min edit never changes that
node field. This recipe tightens an unused envelope; actual boresight/FOV and
geometry are identical to the immediately preceding confirmed 60° trial.

Tower structure is different: sensor mounts, pan/tilt anchors and axes, the
sensor-head translation and the tower-base pose apply from config/towers.yaml and
config/sensors.yaml (the reference's GEO rows). scripts/run_example.py writes them
into the run's world and the simulator publishes the same frame tree on
sensor_geometry, so the devices and every client that reads that stream move
together; for example tower_types.standard.sensors.lrf_range.mount.translation_m in
config/towers.yaml moves the LRF and the
operator station's laser mark. Do not set those fields in a world: preflight
refuses it, and the scene Supervisor stops a directly opened world whose fields
differ from configuration. Physical/visual sizes and inertias still follow the
reference's mirror mapping.
Changing random_seed alone does not reseed analytic paths or WorldInfo.
Base/mast masses are unwired declarations, not physical masses. Such settings
are not working YAML knobs and must not be presented as tested tunables.

## Restore and recheck

After stopping owned processes, restore exact original bytes:

```shell
cp outputs/config_backup_01/sensors.yaml config/sensors.yaml
cp outputs/config_backup_01/my_example.wbt worlds/my_example.wbt
cmp outputs/config_backup_01/sensors.yaml config/sensors.yaml
cmp outputs/config_backup_01/my_example.wbt worlds/my_example.wbt
python scripts/preflight.py run my_example
python -m unittest discover -s tests -v
```

Repeat a baseline receiver/run in new `_restored_01` directories: Camera 1 should
again report 70°, and all checks pass. Keep the backup and failed trial evidence.
Ctrl+C in the launch terminal closes only that launcher's Webots; Ctrl+C stops
the receiver. If a manual app is open, Space then Q sends STOP/exits before rig
shutdown. See [safe lifecycle](../getting-started/first-run.md).

Network settings follow the same ownership rule: restart rig and affected peers;
coordinate the core endpoint with tracker.yaml mirrors. Use the worked
[custom-codec restoration](custom-codecs.md) for a real packet-level example.
Do not change rates, physics, gains, queue/pacing limits or transport semantics
just to complete this tutorial. The 8 ms / 25 fps default remains unchanged;
50 fps remains EXPERIMENTAL.
