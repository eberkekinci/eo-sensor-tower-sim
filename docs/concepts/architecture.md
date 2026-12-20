# Architecture and source navigation

Shared Python code lives in `src/`. Webots starts the small entry points under
`controllers/`, which load the checkout's editable `.venv`, set the project path
and start `eo_runtime.controllers.{tower,scene}` (`network` is the tower's
vehicle-level base class and `tower_runtime` one tower's runtime; neither is a
standalone controller). You do not need to set
PYTHONPATH. Keeping the implementation under eo_runtime also avoids name clashes
with Webots controller files. Existing `eo_*` imports, codec module strings and
Webots controller names and arguments still work.

| Home | Responsibility |
|---|---|
| `src/eo_acquisition` | Fixed device names, discovery, samples, timestamping, adapters |
| `src/eo_gimbal_control` | Command validation, freshness, timeout/decay, motor limit protection |
| `src/eo_pipeline` | Bounded queues, workers, paced output emitter and sender spacing |
| `src/eo_network` | Neutral records, codecs, RTP clocks, native/Python transport backends |
| `src/eo_operator` | OP1 manual requests/status, authority and safety integration |
| `src/eo_tracking` | Shared measurement projection, gyro/feedforward, persistent offsets and the swappable track controller (`controller.py` base class, default PID in `pid.py`) |
| `src/eo_runtime` | Explicit root/resource context, immutable-epoch pacing, logging, build policy and controller composition |
| `src/eo_scenarios` | Deterministic target motion, scenario paths, graphics asset transform and scene helpers |
| `src/eo_cli` | Public configure/build/run/monitor/command/scaffold implementations |
| `example_apps/manual_control` | External console, key decoder and terminal status display |
| `example_apps/tracker` | Optional OpenCV appearance client and native receivers |
| `scripts` | Stable public command paths and compatibility forwarding entries |
| `tools` | Maintainer asset/world/native builders, probes, scorers and source exporter |

Acquisition crosses bounded queues before conversion/encoding/network work.
`eo_network` codecs convert neutral records; frame-level native calls through
`native/eo_net_bridge` release the GIL and delegate RFC 4175 to `external/udp_rtp`.
Camera queues drop oldest; movement requests use latest-valid-command-wins.
The default paced emitter owns scheduled releases, not acquisition timestamps.
See [time and delivery](time-and-paced-output.md).

Both [example apps](../../example_apps/README.md) are separate external clients.
The appearance tracker sends captured-frame EOM2 measurements to shared tower
control, which turns them into rates; trackers never command motor rates.
The console sends OP1 requests. Neither app accesses Webots devices or truth.
The vehicle layout (`config/towers.yaml` tower types and towers, plus the camera
catalog in `config/sensors.yaml`) is loaded once into one validated layout. The
tower controller composes one runtime per tower (devices, safety, operator and
track control, outputs) plus the vehicle-level parts (pacing, pipeline, vehicle
IMU, sensor geometry). A copied tower's streams are keyed `<tower>/<stream>`
inside the runtime and leave on its own port block with the plain names; the
launcher adds its node to the world (a tower riding another's sensor head goes
into that node's `headSlot`) and `eo_runtime.placement` checks that the towers
stay clear of each other and of the vehicle, a riding tower over its parent's tilt range. Clients, the run checker and the tracking debugger take
the camera set and each camera's colour from that layout or from the
`sensor_geometry` stream; the scene Supervisor owns scripted target poses
and graphics animation. New scenes share these implementations.

Worlds, PROTOs, templates, native sources and common configuration each have a
directory at the repository root. Scenarios live under `config/scenarios/NAME.yaml`; an explicit
`config/NAME.yaml` fallback supports existing customization only when the grouped
copy is absent. Having both is an error. Entry points supply the checkout root;
assets/config/native libraries do not depend on caller CWD or package location.
Default codecs retain their module paths. Legacy custom modules under
`controllers/` remain importable through the entry bootstrap; new extensions
should be installed packages under `src/` with `__init__.py`.

See [shared tracking contract](../reference/tracking-control.md),
[configuration](../reference/configuration.md), [packet interfaces](../reference/protocols.md)
and [runtime compatibility](../getting-started/runtime-compatibility.md). Use the [integration tutorials](../tutorials/build-a-control-client.md) for complete live workflows.
