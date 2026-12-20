# Configuration ownership and application

Use this reference to see which settings take effect, where they are read and
which Webots fields need matching edits. The defaults describe the shipped source;
changes still need to meet the project requirements. See
[requirements](requirements.md), [frames](frames-and-units.md),
[scenario authoring](../tutorials/create-a-world.md) and the worked
[configuration change](../how-to/change-configuration.md).

There is **no hot file reload**. Stop the rig and its clients before editing.
For each application ID below, restart the component that reads the edited file;
no Python/native rebuild is needed for data-only edits. A world/PROTO mirror
requires a fresh Webots load. Rebuild native code only when native source/ABI
changes; rerun configure when runtime identity/assets change. Runtime OP1/EOT1
zoom, measurements/gyro flags, offsets and authority are commands, not file edits.
The launcher uses a temporary sibling world and does not write config defaults.

“Declared” means not wired to this runtime path, even if a YAML loader stores
the value. Editing that key alone cannot change its advertised physical effect.
An unchecked declaration has no enforced loader range; the table states the
required physical or semantic range. Some older loaders coerce strings, booleans
or numbers, or omit finite checks; use the listed types and finite values even
when a loader accepts something else. A successful load alone does not establish
that a configuration is physically sensible.

## Application points, restart and validation

All source paths below are relative to the repository. Each setting's row names
one of these IDs, so its consumer, startup/runtime behavior, restart and checks
are explicit without repeating them hundreds of times.

| ID | Actual loader → application; restart after edit | Relevant checks / limitation |
|---|---|---|
| A | src/eo_acquisition/config_loader.py load_acquisition_config → discovery.py enable/getSamplingPeriod; restart rig | test_acquisition, test_timing_profiles; observed timestamps/sequences on receive_streams |
| F | same loader → discovery._verify_cameras setFov/getFov, adapters.CameraFovAdapter/FiniteRateFovActuator; startup envelope, runtime preset commands; restart rig for YAML | test_acquisition, test_continuous_pan, complete metadata/FOV + camera GUI; worker-side FOV timing limitation remains |
| O | acquisition loader stores output; the network config derives each camera's wire colour from it (rgb → bgra8_color, otherwise bgra8_mono); the network controller replaces CameraProducer with eo_pipeline.raw_camera.RawCameraProducer; clients take colour from the same output | test_network, test_camera_layouts; an explicit network source_format must agree |
| R | acquisition loader range → producers.LrfProducer flags device return; restart rig | test_acquisition/test_network; range/resolution/noise still require PROTO mirrors for physical response |
| M | acquisition loader stores motor max torque/velocity and validates command envelope; MotorRateAdapter applies setPosition(inf)/setVelocity, never setAvailableTorque/setAcceleration; the launcher writes the maxima into the Motor fields (GEO) | test_acquisition/test_gimbal_control + real physics/limit/control tests |
| GEO | src/eo_runtime/geometry.py → run_example writes each tower's EoSensorTower fields (structure, pan/tilt sizes, masses and inertias, damping, motor torque/velocity, camera slots and FOV envelope, device prefix) and the EoVehicleImu mount into the temporary world, the network controller publishes the frame tree on sensor_geometry, the scene Supervisor stops a run whose world differs; restart rig and geometry clients | test_sensor_geometry; spatial changes still need a GUI/boresight check; centers of mass, motor acceleration, camera resolution and LRF optics stay PROTO fields |
| D | declaration only in common YAML; not applied by public launcher/controllers | inspect matching world/PROTO; new spatial changes need GUI, physics/boresight/timing regression; no automatic mirror validator |
| G | src/eo_gimbal_control/config.py load_control_config → safety.GimbalCommandController; restart rig | test_gimbal_control, test_continuous_pan; real socket timeout/limits/center; continuous_pan overrides pan policy limits |
| GQ | same loader stores state_capacity → bounded safety state history; restart rig | test_gimbal_control; distinct from pipeline gimbal_state queue |
| P | src/eo_pipeline/config.py → pipeline.DataPipeline / ConsumerWorker; startup workers/queues; restart rig | test_pipeline/test_paced_consumer + queue_stats/network_summary, load and arrival revalidation after tuning |
| PC | pipeline command-slot settings are implemented by DataPipeline.submit_command; current tower uses NetworkCommandSource/OperatorSource instead | test_pipeline; these keys do not size the live inbound socket queues |
| E | src/eo_pipeline/emitter.py load_emitter_config → PacedEmitter/PacedConsumer, network controller at startup; restart rig | test_paced_emitter/test_paced_consumer; paced only, --unpaced bypasses both; profile overrides latency/min_spacing |
| N | src/eo_network/config.py load_network_config → controllers/network.py, backends/native.py, senders.py; restart rig and affected receivers | test_network/test_custom_protocol; complete RTP/sidecar/socket evidence; native transport/rate gates when affected |
| ND | network declarations/labels do not select the named protocol/epoch implementation | protocol labels cannot change fixed RFC4175/UDP or modulo clock; no Webots mirror |
| CRC | network loader stores validate_crc; NetworkCommandSource uses it only when constructing its own default codec | public controller supplies a separately loaded codec, so this flag does not disable its EOT1 CRC; test_custom_protocol/test_network |
| OP | src/eo_operator/config.py → eo_operator.control/source and manual_control.app; startup on both sides, runtime OP1 requests; restart rig + console | test_manual_console/test_continuous_pan + real STOP/barrier/nudge/lease checks; continuous_pan requires world stops |
| T | src/eo_tracking/config.py → shared control/PID/MeasurementProducer; restart rig and producer/app readers | tracking-control.md §9 defines types/defaults/effects; test_tracking_control/test_tracking_offsets; no Webots mirror |
| TP | src/eo_acquisition/timing_profiles.py → acquisition private overlay, world_generation.generate_world, pacer/emitter overrides and tracker config; restart rig/apps | test_timing_profiles/test_preflight; only baseline_25fps and experimental camera_50fps exposed by launcher |
| ASSET | src/eo_runtime/assets.py at run preflight or standalone check | Restart the check/launcher; finite HTTP timeout only, no simulation timing or Webots mirror; test_world_assets |
| ASSET | src/eo_runtime/assets.py, startup preflight and standalone check | reread at each check/launch; no simulation-loop work; test_world_assets covers cache/HTTP/failure paths |
| B | src/eo_runtime/build_policy.py + eo_cli/configure.py verify installed identity/ancestry, local receipt; rerun configure + affected runtime tests | test_build_identity/test_preflight; runtime.md owns compatibility; simulator display label is separate |
| W | src/eo_runtime/wall_pacer.py load_pacer_config → scene.SceneSupervisor; restart rig | test_wall_pacer, recorded actual pacing, capacity and full 120/600/1800 s gate after timing changes |
| S | tools/validation/score_moving_cars_pacing.py and eo_cli/eo_net_monitor.py read scoring policy | restart scorer/monitor after edit; does not control physics; keep the acceptance limits unchanged |
| L | src/eo_runtime/csv_log.py CsvLog creates bounded async writers; startup rig | queue capacity int≥1; join (0,30] s; full truth grid and close() detects dropped log rows |
| AN | src/eo_scenarios/propeller_animation.py → common scene Supervisor each tick | restart rig; test_propeller_animation + visual blade-motion check; graphics speed is not physical RPM |
| SC | src/eo_scenarios/targets.py load_fleet/build_fleet → scene Supervisor scripted pose writes | restart rig; test_targets/test_single_drone/test_scenario_authoring, check_scenario_run + GUI; scenario tutorial owns motion meanings |
| CITY | eo_scenarios.paths.declares_city_scene, eo_cli.run_example.load/apply_traffic_settings, moving_cars.load/apply_pedestrians → temporary world fields/stock SUMO and pedestrian controllers | restart rig; test_moving_cars_traffic/test_moving_cars_pedestrians/test_scenario_authoring; actual active pose/gait evidence required; copied names supported |
| LAY | src/eo_acquisition/layout.py build_layout via config_loader.load_layout → acquisition, policy, geometry and tracker configuration (one tower's values in the pre-layout shapes); restart rig and apps | test_layout, test_tower_copies and the layout, dual, stacked and riding goldens; one to three towers; a catalog camera on no tower is not rendered |
| APP | example_apps/tracker/config.py load_config → existing tracker UI/receivers/sender; restart tracker | test_tracker_*; optional OpenCV, endpoint cross-checks with network.yaml; no Webots mirror |

## Mirrors and frames that need special care

Camera resolution is checked against Webots but never resized by YAML. Each
carried camera's default FOV and Zoom min/max are written into the run's world
from YAML (GEO), and set again at startup; discovery still checks that the
actual envelope contains the configured one. A camera with `fov_commandable: false`
stays fixed per run at its `fixed` FOV (every shipped camera zooms). A camera's `output` sets its colour end to
end: the wire format (`rgb` streams colour, `grayscale_app_level` streams
monochrome), the metadata pixel code and the client decoding. The network
`source_format` keys are optional; if present they must agree with `output`.

The towers (tower-base pose, pan/tilt anchors and axes, sensor-head
translation, every sensor mount, pan/tilt sizes, masses and inertias, damping,
motor torque/velocity, camera slots and FOV envelope) and the vehicle IMU mount
are owned by config/towers.yaml and config/sensors.yaml: scripts/run_example.py
writes them into the temporary world, the simulator publishes the frame tree on
sensor_geometry, and the scene Supervisor stops a run whose world differs (for
example a world opened directly after a config edit). A world must not set
those EoSensorTower or EoVehicleImu fields itself. Each EoSensorTower node is
matched to a configured tower by its towerName (omitted: tower_a); a missing or
extra tower is refused. Pan/tilt dynamic bodies have Physics nodes;
tower_base and mast are **visual shapes under a Pose**. Their YAML masses/inertias
are not added to the vehicle by EoSensorTower, so editing those YAML masses does
not change load or stability. Center-of-mass and motor acceleration fields are
PROTO-only. The reusable PROTO default has ±180° pan; all three shipped worlds
override both stops to 0 for continuous rotation. operator.continuous_pan=true
overrides software pan limits to infinities. validate_pan_world checks only this
pan mirror; it does not validate every transform/physical field.

Mounts are parent-to-child. Sensors YAML gives the vehicle IMU in **vehicle**
coordinates (0,0,0.34); it is its own EoVehicleImu node in the vehicle's
extensionSlot, so its translation is that vehicle-frame mount unchanged.
All camera/payload/LRF mounts are local to SENSOR_HEAD; sensorHeadTranslation
(0.10,0,0) and pan/tilt anchors are already in the parent chain. Never add those
offsets again. [Frame table](frames-and-units.md) gives frozen axes/devices.

simulation.random_seed is parsed but not applied to WorldInfo.randomSeed or
analytic trajectories; traffic.seed alone seeds stock SUMO. simulation frame
labels do not rotate the scene. Several desktop-policy/acceptance declarations
are not performed by ordinary run_example; long-test operators must inhibit
idle/suspend/DPMS and restore state as described in validation.md. --headless
uses stricter invalidation-stop behavior; a visual GUI run may continue unpaced
after invalidation, so always inspect its summary.

pipeline.emitter.latency_steps and min_spacing_ms are overlaid by the selected
timing profile in both preflight and runtime. Changing only those two pipeline
entries will not change public launches. Profile timing also changes temporary
WorldInfo.basicTimeStep and both controller arguments; baseline source periods
must still match timing_grid and the declared default profile before overlays.

The baseline timing cross-check uses Camera 1 and the payload IMU as the
representatives, plus joint state and LRF. It does not independently force
Cameras 2/3 or the vehicle IMU to equal those periods. Requirements still demand
the exact common baseline rates. Do not treat a loader pass as proof that every
sensor rate is compliant; measure all streams. Selecting the experimental
profile overlays every device period explicitly. Measure each stream rather
than relying on the representative checks alone.

## Tower layout

`config/towers.yaml` (formerly `config/gimbal.yaml`) declares tower types and
the towers the vehicle carries ([requirements](requirements.md#towers-and-cameras)):

```yaml
tower_types:
  standard:               # structure, bodies, joints, motors, damping, limits,
    ...                   # command safety, center, queues, head sensors
towers:
  tower_a:
    type: standard
    mount: { translation_m: [0.0, 0.0, 0.28], rotation_axis_angle: [0, 0, 1, 0.0] }
    cameras: [cam1, cam2, cam3]   # one to three catalog cameras
    port_block: 0                 # shipped ports and unprefixed names
    overrides: {}                 # optional; deep-merged over the type, known keys only
```

`config/sensors.yaml` keeps the camera catalog (`cam1`, `cam2`, `cam3`, each with
a fixed `id`) and the vehicle IMU; the payload IMU, LRF and position sensors move
into the tower type. The launcher writes every type-owned physical value
(sizes, masses, inertias, damping, motor torque and velocity) and every mount
into each tower of the run's world, so a world sets only per-world choices such
as pan stops and camera anti-aliasing. A camera slot the tower does not carry is
not built (`cam<n>Present FALSE`). A catalog camera is named `cam<id>`; it keeps
its id, SSRC and ports on whichever tower carries it, and a camera on no tower
has no stream.

A layout lists one to three towers. The first tower uses port block 0; the
launcher adds a copy of the world's tower node for each later tower
(`DEF EO_SENSOR_TOWER_<NAME>`), and preflight refuses towers that can run into
each other or the vehicle, or a camera that looks across the vehicle or another
tower at home
([run two towers](../how-to/use-two-towers.md)).

A tower may mount on an earlier tower instead of the vehicle (`mount.parent`):
`<tower>/tower_base` fixes it on that tower's base, and the launcher draws a
bracket behind the lower tower; `<tower>/sensor_head` makes it ride that tower's
pan and tilt, and the launcher nests its node in the lower node's `headSlot`
(with a spacer when its base is above the head). Its translation and rotation
are in the parent frame. A riding tower carries no tower, and a head carries at
most one. Preflight also refuses a riding tower that can hit its parent over the
parent's tilt range. Brackets and spacers are aluminium Solids (2700 kg/m³)
with collision boxes; their mass joins the vehicle or the lower tilt assembly.

At run time each tower has its own devices, safety layer, operator and track
controller, tracker input and OP1 port; the vehicle IMU, sensor geometry and the
step loop are one per vehicle (port table in the
[protocol reference](protocols.md)). A copied tower writes its operator results
under `operator/<tower>/`.

## Key-by-key audit

Types are intended YAML/JSON types (number permits int or float); all numbers
must be finite. Default is the actual current source value, including arrays.
The range column distinguishes enforced conditions from unchecked declarations.
Application IDs above supply loader, application time/restart and validation.
An em dash mirror means no corresponding Webots field; D rows require explicit
world/PROTO maintenance. All changes invalidate affected results even if a loader
accepts them. The tutorials use the supplied rates, physics and limits.

### config/towers.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `towers.tower_a.type` | string; `"standard"` | name of a tower type under tower_types | LAY | — |
| `towers.tower_a.mount.parent` | string; `"vehicle"` | `vehicle`, `<tower>/tower_base` (fixed on an earlier tower's base) or `<tower>/sensor_head` (riding an earlier tower's pan and tilt); translation and rotation in that frame | LAY | — |
| `towers.tower_a.mount.translation_m` | array; `[0.0,0.0,0.28]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `towers.tower_a.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | axis-angle [unit axis,radians]; finite, checked at preflight | GEO | see mechanical mirror table below; base/mast mass has no node |
| `towers.tower_a.cameras` | array; `["cam1","cam2","cam3"]` | one to three catalog camera names; a camera on at most one tower; three cameras per layout at most | LAY | camera slots present in the tower's EoSensorTower |
| `towers.tower_a.port_block` | number; `0` | integer ≥0, unique; the first tower uses 0 (shipped ports, unprefixed names); block k adds k × `network.port_block_step` to the tower's telemetry, tracker and OP1 ports | LAY | — |
| `towers.tower_a.overrides` | object; `{}` | deep-merged over the type; only keys the type has; lists replace; `camera_mounts.<camera>` overrides a carried camera's mount | LAY | as the overridden key |
| `tower_types.standard.structure.tower_base.size_m` | array; `[0.25,0.2,0.04]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tower_base.mass_kg` | number; `4.0` | kg; unchecked; positive dynamic mass | D | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tower_base.inertia_matrix_kg_m2` | array; `[[0.055,0.075,0.115],[0.0,0.0,0.0]]` | kg·m² [Ixx,Iyy,Izz;Ixy,Ixz,Iyz]; unchecked; physical positive definite + triangle inequalities | D | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.mast.size_m` | array; `[0.05,0.05,0.28]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.mast.mass_kg` | number; `2.0` | kg; unchecked; positive dynamic mass | D | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.mast.inertia_matrix_kg_m2` | array; `[[0.045,0.045,0.005],[0.0,0.0,0.0]]` | kg·m² [Ixx,Iyy,Izz;Ixy,Ixz,Iyz]; unchecked; physical positive definite + triangle inequalities | D | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.pan_body.size_m` | array; `[0.14,0.14,0.05]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.pan_body.mass_kg` | number; `1.5` | kg; finite, checked at preflight; positive dynamic mass | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.pan_body.inertia_matrix_kg_m2` | array; `[[0.008,0.008,0.01],[0.0,0.0,0.0]]` | kg·m² [Ixx,Iyy,Izz;Ixy,Ixz,Iyz]; finite, checked at preflight; physical positive definite + triangle inequalities | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tilt_assembly.body_size_m` | array; `[0.1,0.1,0.08]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tilt_assembly.sensor_head_size_m` | array; `[0.16,0.12,0.1]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tilt_assembly.sensor_head_translation_m` | array; `[0.1,0.0,0.0]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tilt_assembly.mass_kg` | number; `2.0` | kg; finite, checked at preflight; positive dynamic mass | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.tilt_assembly.inertia_matrix_kg_m2` | array; `[[0.01,0.015,0.018],[0.0,0.0,0.0]]` | kg·m² [Ixx,Iyy,Izz;Ixy,Ixz,Iyz]; finite, checked at preflight; physical positive definite + triangle inequalities | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.anchors.pan_m` | array; `[0.0,0.0,0.305]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.structure.anchors.tilt_m` | array; `[0.0,0.0,0.05]` | metres vec3; finite, checked at preflight; sizes positive | GEO | see mechanical mirror table below; base/mast mass has no node |
| `tower_types.standard.limits.pan.min_deg` | number; `-180` | degrees finite min<max; tilt ±60 baseline; pan overridden when continuous_pan | G | pan/tiltMinStopRad / MaxStopRad; radians, pan zeros when continuous |
| `tower_types.standard.limits.pan.max_deg` | number; `180` | degrees finite min<max; tilt ±60 baseline; pan overridden when continuous_pan | G | pan/tiltMinStopRad / MaxStopRad; radians, pan zeros when continuous |
| `tower_types.standard.limits.tilt.min_deg` | number; `-60` | degrees finite min<max; tilt ±60 baseline; pan overridden when continuous_pan | G | pan/tiltMinStopRad / MaxStopRad; radians, pan zeros when continuous |
| `tower_types.standard.limits.tilt.max_deg` | number; `60` | degrees finite min<max; tilt ±60 baseline; pan overridden when continuous_pan | G | pan/tiltMinStopRad / MaxStopRad; radians, pan zeros when continuous |
| `tower_types.standard.axes.pan_axis` | array; `[0,0,1]` | unit vector3; frozen pan +Z / tilt +Y; finite, checked at preflight | GEO | panAxis / tiltAxis |
| `tower_types.standard.axes.tilt_axis` | array; `[0,1,0]` | unit vector3; frozen pan +Z / tilt +Y; finite, checked at preflight | GEO | panAxis / tiltAxis |
| `tower_types.standard.motors.pan_motor.node_type` | string; `"RotationalMotor"` | string RotationalMotor; frozen table verifies actual type | D | Motor type |
| `tower_types.standard.motors.pan_motor.max_torque_nm` | number; `20.0` | N·m; only finite parsed; physical >0 | M, GEO | pan/tiltMotorMaxVelocityRadS or MaxTorqueNm, written by the launcher |
| `tower_types.standard.motors.pan_motor.max_velocity_rad_s` | number; `2.0944` | rad/s; finite >0 | M, GEO | pan/tiltMotorMaxVelocityRadS or MaxTorqueNm, written by the launcher |
| `tower_types.standard.motors.tilt_motor.node_type` | string; `"RotationalMotor"` | string RotationalMotor; frozen table verifies actual type | D | Motor type |
| `tower_types.standard.motors.tilt_motor.max_torque_nm` | number; `20.0` | N·m; only finite parsed; physical >0 | M, GEO | pan/tiltMotorMaxVelocityRadS or MaxTorqueNm, written by the launcher |
| `tower_types.standard.motors.tilt_motor.max_velocity_rad_s` | number; `1.5708` | rad/s; finite >0 | M, GEO | pan/tiltMotorMaxVelocityRadS or MaxTorqueNm, written by the launcher |
| `tower_types.standard.damping.pan_damping` | number; `0.5` | N·m·s/rad; finite ≥0, checked at preflight | GEO | panJointDampingNms / tiltJointDampingNms |
| `tower_types.standard.damping.tilt_damping` | number; `0.5` | N·m·s/rad; finite ≥0, checked at preflight | GEO | panJointDampingNms / tiltJointDampingNms |
| `tower_types.standard.rate_command_range.pan_rate_rad_s` | array; `[-2.0944,2.0944]` | rad/s [negative,positive], straddles zero, abs(bound)≤configured max_velocity | M | software envelope; physical maxVelocity must cover it |
| `tower_types.standard.rate_command_range.tilt_rate_rad_s` | array; `[-1.5708,1.5708]` | rad/s [negative,positive], straddles zero, abs(bound)≤configured max_velocity | M | software envelope; physical maxVelocity must cover it |
| `tower_types.standard.command_safety.timeout_s` | number; `0.2` | s >0 | G | — |
| `tower_types.standard.command_safety.decay_profile` | string; `"linear"` | string linear or exponential | G | — |
| `tower_types.standard.command_safety.decay_time_s` | number; `0.1` | s >0; exponential snaps after 5 time constants | G | — |
| `tower_types.standard.command_safety.startup_zero` | boolean; `true` | boolean true required | G | — |
| `tower_types.standard.limit_approach.approach_region_deg` | number; `5.0` | degrees >0, 2×region < each configured travel before continuous override | G | software shaping; keep physical stops consistent |
| `tower_types.standard.center.pan_center_deg` | number; `0.0` | degrees within configured pan limits | G | — |
| `tower_types.standard.center.tilt_center_deg` | number; `0.0` | degrees within tilt limits | G | — |
| `tower_types.standard.center.center_rate_rad_s` | number; `0.5` | rad/s >0 within both motor command ranges | G | — |
| `tower_types.standard.center.approach_region_deg` | number; `8.0` | degrees > deadband | G | — |
| `tower_types.standard.center.deadband_deg` | number; `0.2` | degrees >0 | G | — |
| `tower_types.standard.queues.gimbal_state_capacity` | number; `64` | integer ≥1 samples | GQ | — |
| `tower_types.standard.queues.command_latest_only` | boolean; `true` | boolean true required (latest-valid only) | G | — |
| `tower_types.standard.sensors.payload_imu.frame` | string; `"sensor_head"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.sampling_period_ms` | number; `8` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `tower_types.standard.sensors.payload_imu.components.payload_imu_inertial.node_type` | string; `"InertialUnit"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.components.payload_imu_inertial.units` | string; `"rad"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.components.payload_imu_gyro.node_type` | string; `"Gyro"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.components.payload_imu_gyro.units` | string; `"rad/s"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.components.payload_imu_accel.node_type` | string; `"Accelerometer"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.components.payload_imu_accel.units` | string; `"m/s^2"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.payload_imu.mount.translation_m` | array; `[0.0,0.0,0.04]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `tower_types.standard.sensors.payload_imu.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `tower_types.standard.sensors.lrf_range.node_type` | string; `"DistanceSensor"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.lrf_range.sensor_type` | string; `"laser"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.lrf_range.frame` | string; `"sensor_head"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.lrf_range.sampling_period_ms` | number; `40` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `tower_types.standard.sensors.lrf_range.units` | string; `"m"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.lrf_range.range_m` | array; `[0.0,2000.0]` | metres [min,max]; 0≤min<max; flags only | R | lrfLookupTable [distance_m,return_value,noise] rows |
| `tower_types.standard.sensors.lrf_range.resolution_m` | number; `0.05` | metres; parsed finite but not applied; physical >0 | D | lrfResolutionM / DistanceSensor.resolution |
| `tower_types.standard.sensors.lrf_range.noise.enabled` | boolean; `false` | boolean enabled / std metres ≥0; unchecked; no application-level noise is implemented | D | lrfLookupTable noise column is Webots relative noise, not gaussian_std_m |
| `tower_types.standard.sensors.lrf_range.noise.gaussian_std_m` | number; `0.0` | boolean enabled / std metres ≥0; unchecked; no application-level noise is implemented | D | lrfLookupTable noise column is Webots relative noise, not gaussian_std_m |
| `tower_types.standard.sensors.lrf_range.mount.translation_m` | array; `[0.105,0.0,-0.03]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `tower_types.standard.sensors.lrf_range.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `tower_types.standard.sensors.pan_position_sensor.node_type` | string; `"PositionSensor"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.pan_position_sensor.frame` | string; `"pan"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.pan_position_sensor.sampling_period_ms` | number; `8` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `tower_types.standard.sensors.pan_position_sensor.units` | string; `"rad"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.tilt_position_sensor.node_type` | string; `"PositionSensor"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.tilt_position_sensor.frame` | string; `"tilt"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `tower_types.standard.sensors.tilt_position_sensor.sampling_period_ms` | number; `8` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `tower_types.standard.sensors.tilt_position_sensor.units` | string; `"rad"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |

### config/network.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `network.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.backend` | string; `"udp_rtp"` | string udp_rtp required for all-three-video; pure_python has no video | N | — |
| `network.protocol` | string; `"eot1"` | nonempty alias or installed module:Class; fallback eot1 if omitted | N | — |
| `network.command_protocol` | string; `"eot1"` | nonempty alias or installed module:Class; fallback eot1 if omitted | N | — |
| `network.backends.udp_rtp.library_path` | optional string; omitted (this OS's `build/eo_net_bridge/libeo_net_bridge.so`, `eo_net_bridge.dll` or `libeo_net_bridge.dylib`) | path string to built native bridge; relative to explicit checkout root; must be this OS's library format | N | — |
| `network.transport.video_protocol` | string; `"rtp_rfc4175"` | string descriptive label; fixed implementation remains RFC4175/UDP and modulo 2³² | ND | — |
| `network.transport.telemetry_protocol` | string; `"udp_eot1"` | string descriptive label; fixed implementation remains RFC4175/UDP and modulo 2³² | ND | — |
| `network.transport.path_mtu_bytes` | number; `1500` | integer bytes ≥576; native usable packet size/path limits also apply | N | — |
| `network.transport.send_buffer_bytes` | number; `8388608` | integer bytes ≥0 intended; OS may clamp actual SO_SNDBUF/SO_RCVBUF; loader coerces | N | — |
| `network.transport.receive_buffer_bytes` | number; `4194304` | integer bytes ≥0 intended; OS may clamp actual SO_SNDBUF/SO_RCVBUF; loader coerces | N | — |
| `network.rtp.clock_rate_hz` | number; `90000` | integer Hz >0, actual step and camera periods must be exact ticks; standard 90000 | N | — |
| `network.rtp.epoch_policy` | string; `"simulation_zero"` | string descriptive label; fixed implementation remains RFC4175/UDP and modulo 2³² | ND | — |
| `network.rtp.epoch_offset_ticks` | number; `0` | integer ticks uint32 | N | — |
| `network.rtp.wrap_handling` | string; `"modulo_2_32_unwrap_at_consumer"` | string descriptive label; fixed implementation remains RFC4175/UDP and modulo 2³² | ND | — |
| `network.rtp.payload_type` | number; `96` | integer 96..127, dynamic RTP payload type | N | — |
| `network.rtp.ssrc.cam1` | number; `235212801` | integer uint32, distinct per camera | N | — |
| `network.rtp.ssrc.cam2` | number; `235212802` | integer uint32, distinct per camera | N | — |
| `network.rtp.ssrc.cam3` | number; `235212803` | integer uint32, distinct per camera | N | — |
| `network.port_block_step` | number; `1000` | integer >0; tower k (its `port_block`) uses each per-tower port (tower telemetry, tracker command channel, OP1) plus k × this step; camera ports never shift; every resulting port must be distinct and ≤65535 | N | — |
| `network.outbound.host` | string; `"127.0.0.1"` | IPv4 address/host string accepted by backend; port preflight uses AF_INET | N | — |
| `network.outbound.video.cam1.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.video.cam1.port` | number; `5600` | integer UDP 1024..65535, all outbound streams distinct; coordinate inbound/OP1/clients | N | — |
| `network.outbound.video.cam1.source_format` | string; optional, not shipped | bgra8_color / bgra8_mono; derived from `cameras.cam1.output` (rgb → bgra8_color, otherwise bgra8_mono); if set, it must agree or startup refuses; gray8 follows the actual converted sample format | N | worker conversion, follows the camera's output |
| `network.outbound.video.cam2.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.video.cam2.port` | number; `5602` | integer UDP 1024..65535, all outbound streams distinct; coordinate inbound/OP1/clients | N | — |
| `network.outbound.video.cam2.source_format` | string; optional, not shipped | bgra8_color / bgra8_mono; derived from `cameras.cam2.output` (rgb → bgra8_color, otherwise bgra8_mono); if set, it must agree or startup refuses; gray8 follows the actual converted sample format | N | worker conversion, follows the camera's output |
| `network.outbound.video.cam3.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.video.cam3.port` | number; `5604` | integer UDP 1024..65535, all outbound streams distinct; coordinate inbound/OP1/clients | N | — |
| `network.outbound.video.cam3.source_format` | string; optional, not shipped | bgra8_color / bgra8_mono; derived from `cameras.cam3.output` (rgb → bgra8_color, otherwise bgra8_mono); if set, it must agree or startup refuses; gray8 follows the actual converted sample format | N | worker conversion, follows the camera's output |
| `network.outbound.video_metadata.cam1.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.video_metadata.cam1.port` | number; `5601` | integer UDP 1024..65535, all outbound streams distinct; coordinate inbound/OP1/clients | N | — |
| `network.outbound.video_metadata.cam2.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.video_metadata.cam2.port` | number; `5603` | integer UDP 1024..65535, all outbound streams distinct; coordinate inbound/OP1/clients | N | — |
| `network.outbound.video_metadata.cam3.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.video_metadata.cam3.port` | number; `5605` | integer UDP 1024..65535, all outbound streams distinct; coordinate inbound/OP1/clients | N | — |
| `network.outbound.telemetry.vehicle.vehicle_imu.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.telemetry.vehicle.vehicle_imu.port` | number; `5711` | integer UDP 1024..65535, all outbound streams distinct, including each further tower's copy at port + block × `port_block_step`; coordinate inbound/OP1/clients | N | — |
| `network.outbound.telemetry.vehicle.sensor_geometry.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false (clients then draw no laser mark) | N | — |
| `network.outbound.telemetry.vehicle.sensor_geometry.port` | number; `5715` | integer UDP 1024..65535, all outbound streams distinct, including each further tower's copy at port + block × `port_block_step`; coordinate inbound/OP1/clients | N | — |
| `network.outbound.telemetry.vehicle.sensor_geometry.period_s` | number; `1.0` | simulation seconds 0.1..60, a whole number of physics steps; static tree repeated for late clients | N | — |
| `network.outbound.telemetry.vehicle.scene_truth.enabled` | boolean; `false` | must stay false: `run_example.py --truth-stream` is the debug truth stream's only switch, and preflight refuses `true` without it | N | — |
| `network.outbound.telemetry.vehicle.scene_truth.port` | number; `5716` | integer UDP 1024..65535, distinct from every other endpoint; the scene Supervisor sends to it and the oracle tracker binds it ([scene truth](protocols.md#scene-truth-debug-only)); optional, needed only for `--truth-stream` | N | — |
| `network.outbound.telemetry.tower.payload_imu.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.telemetry.tower.payload_imu.port` | number; `5710` | integer UDP 1024..65535, all outbound streams distinct; port block 0's port, tower k adds k × `network.port_block_step`; coordinate inbound/OP1/clients | N | — |
| `network.outbound.telemetry.tower.lrf_range.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.telemetry.tower.lrf_range.port` | number; `5712` | integer UDP 1024..65535, all outbound streams distinct; port block 0's port, tower k adds k × `network.port_block_step`; coordinate inbound/OP1/clients | N | — |
| `network.outbound.telemetry.tower.pan_tilt_state.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.telemetry.tower.pan_tilt_state.port` | number; `5713` | integer UDP 1024..65535, all outbound streams distinct; port block 0's port, tower k adds k × `network.port_block_step`; coordinate inbound/OP1/clients | N | — |
| `network.outbound.telemetry.tower.gimbal_state.enabled` | boolean; `true` | boolean; network and every carried camera's video must be true; metadata/telemetry may be false | N | — |
| `network.outbound.telemetry.tower.gimbal_state.port` | number; `5714` | integer UDP 1024..65535, all outbound streams distinct; port block 0's port, tower k adds k × `network.port_block_step`; coordinate inbound/OP1/clients | N | — |
| `network.inbound.command_channel.bind_host` | string; `"127.0.0.1"` | IPv4 address/host string accepted by backend; port preflight uses AF_INET | N | — |
| `network.inbound.command_channel.port` | number; `5820` | integer UDP 1024..65535, distinct from every outbound and OP1 port; port block 0's port, tower k adds k × `network.port_block_step`; coordinate clients | N | — |
| `network.inbound.command_channel.receive_timeout_ms` | number; `100` | positive integer; entries / milliseconds / bytes by suffix; diagnostic capacity only int-coerced | N | — |
| `network.inbound.command_channel.max_datagram_bytes` | number; `1024` | positive integer; entries / milliseconds / bytes by suffix; diagnostic capacity only int-coerced | N | — |
| `network.inbound.command_channel.queue_capacity` | number; `64` | positive integer; entries / milliseconds / bytes by suffix; diagnostic capacity only int-coerced | N | — |
| `network.inbound.command_channel.validate_crc` | boolean; `true` | boolean; explicit loaded codecs own actual CRC behavior | CRC | — |
| `network.diagnostics.capacity` | number; `4096` | positive integer; entries / milliseconds / bytes by suffix; diagnostic capacity only int-coerced | N | — |
| `network.diagnostics.echo` | boolean; `false` | boolean; terminal diagnostic echo on loop can affect pacing | N | — |
| `network.diagnostics.stats_interval_s` | number; `1.0` | seconds >0 intended; loader float-coerces, tower status-health refresh only | N | — |

### config/operator.json

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `codec` | string; `"op1"` | nonempty string op1 or installed codec class | OP | — |
| `continuous_pan` | boolean; `true` | boolean; true requires both world pan stops=0; false requires ±3.141592 | OP | panMinStopRad / panMaxStopRad |
| `automatic_tracker_authority` | boolean; `true` | boolean; affects measurements only | OP | — |
| `bind_host` | string; `"127.0.0.1"` | string 127.0.0.1 only | OP | — |
| `port` | number; `5800` | integer 1..65535; separate from tracker input and every outbound port; port block 0's port, tower k adds k × `network.port_block_step` (config/network.yaml) | OP | — |
| `queue_capacity` | number; `32` | integer 1..256 messages | OP | — |
| `max_datagram_bytes` | number; `256` | integer bytes 64..4096 | OP | — |
| `receive_timeout_s` | number; `0.02` | seconds; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `heartbeat_hz` | number; `20.0` | Hz >0; receive timeout < 1/hz < command timeout < status timeout | OP | — |
| `command_timeout_s` | number; `0.3` | seconds; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `status_timeout_s` | number; `1.0` | seconds; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `display_refresh_hz` | number; `5.0` | Hz >0 and ≤heartbeat_hz | OP | — |
| `non_tty_status_interval_s` | number; `10.0` | seconds; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `nudge_deg` | number; `0.15` | degrees; tolerance<nudge≤fast_nudge≤pending | OP | — |
| `fast_nudge_deg` | number; `1.0` | degrees; nudge≤fast≤pending | OP | — |
| `max_pending_deg` | number; `3.0` | degrees ≥fast nudge | OP | — |
| `nudge_speed_deg_s` | number; `15.0` | deg/s; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `nudge_acceleration_deg_s2` | number; `90.0` | deg/s²; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `nudge_gain_s_inv` | number; `16.0` | s⁻¹; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `nudge_tolerance_deg` | number; `0.015` | degrees >0, <nudge_deg≤fast_nudge_deg≤max_pending_deg | OP | — |
| `zoom_slew_rate_deg_s` | number; `10.0` | deg/s; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `wheel_speed_rad_s` | number; `0.5` | rad/s >0, ≤fast_wheel_speed≤wheel_max | OP | — |
| `fast_wheel_speed_rad_s` | number; `1.5` | rad/s between wheel_speed and wheel_max | OP | — |
| `wheel_max_rad_s` | number; `4.0` | rad/s ≥fast_wheel_speed | OP | — |
| `wheel_acceleration_rad_s2` | number; `8.0` | rad/s²; finite >0; receive_timeout < heartbeat period < command_timeout < status_timeout where applicable | OP | — |
| `wheel_pulse_s` | number; `0.12` | seconds >0 and ≤command_timeout_s | OP | — |
| `steer_fraction` | number; `0.6` | fraction (0,1] | OP | — |

### config/pipeline.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `pipeline.queues.cam1.capacity` | number; `4` | integer >0 entries | P | — |
| `pipeline.queues.cam1.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.cam2.capacity` | number; `4` | integer >0 entries | P | — |
| `pipeline.queues.cam2.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.cam3.capacity` | number; `4` | integer >0 entries | P | — |
| `pipeline.queues.cam3.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.payload_imu.capacity` | number; `256` | integer >0 entries | P | — |
| `pipeline.queues.payload_imu.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.vehicle_imu.capacity` | number; `256` | integer >0 entries | P | — |
| `pipeline.queues.vehicle_imu.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.pan_tilt_state.capacity` | number; `256` | integer >0 entries | P | — |
| `pipeline.queues.pan_tilt_state.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.gimbal_state.capacity` | number; `256` | integer >0 entries | P | — |
| `pipeline.queues.gimbal_state.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.lrf_range.capacity` | number; `64` | integer >0 entries | P | — |
| `pipeline.queues.lrf_range.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.queues.sensor_geometry.capacity` | number; `4` | integer >0 entries | P | — |
| `pipeline.queues.sensor_geometry.policy` | string; `"drop_oldest"` | string drop_oldest only | P | — |
| `pipeline.commands.latest_valid_only` | boolean; `true` | boolean; latest_valid_only must be true; count_superseded counts overwritten slot values | PC | — |
| `pipeline.commands.count_superseded` | boolean; `true` | boolean; latest_valid_only must be true; count_superseded counts overwritten slot values | PC | — |
| `pipeline.workers.poll_timeout_s` | number; `0.05` | seconds >0 (loader does not reject every NaN/inf); use finite | P | — |
| `pipeline.workers.stop_on_consumer_error` | boolean; `false` | boolean | P | — |
| `pipeline.shutdown.join_timeout_s` | number; `2.0` | seconds >0 (loader does not reject every NaN/inf); use finite | P | — |
| `pipeline.diagnostics.capacity` | number; `4096` | integer >0 entries | P | — |
| `pipeline.diagnostics.echo` | boolean; `false` | boolean | P | — |
| `pipeline.emitter.enabled` | boolean; `true` | boolean; paced default true | E | — |
| `pipeline.emitter.latency_steps` | number; `1` | integer ≥1; profile overrides this file | E | — |
| `pipeline.emitter.min_spacing_ms` | number; `6.0` | ms >0 and <step; profile overrides to exactly .75×step | E | — |
| `pipeline.emitter.sender_spacing_fraction` | number; `0.875` | fraction ≥ emitter spacing/step and <1 | E | — |
| `pipeline.emitter.max_pending_batches` | number; `64` | integer ≥1 batches | E | — |
| `pipeline.emitter.wait_strategy` | string; `"sleep_only"` | sleep_only or sleep_then_spin via pacer (baseline sleep_only) | E | — |
| `pipeline.emitter.large_overrun_invalidation_ms` | number; `250` | ms >step through pacer; converted integer ns | E | — |
| `pipeline.emitter.interruption_recovery_limit` | number; `5` | integer ≥0; after an interruption the run stays invalidated but output resumes on a re-anchored grid with the newest batch (stale backlog discarded, no burst); more than this many interruptions within the window stops the emitter; 0 stops on the first | E | — |
| `pipeline.emitter.interruption_recovery_window_s` | number; `60` | wall seconds >0 when the limit is >0; trailing window for the limit | E | — |

### config/propeller_animation.json

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `enabled` | boolean; `true` | boolean | AN | AnimatedMavic four exposed *BladeRotation fields; set each tick |
| `visual_speed_rad_s` | number; `18.0` | rad/s finite >0, graphics-only | AN | AnimatedMavic four exposed *BladeRotation fields; set each tick |

### config/runtime.json

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `logging_queue_capacity` | number; `4096` | integer rows ≥1 | L | — |
| `logging_join_timeout_s` | number; `5.0` | seconds (0,30] | L | — |

Scenarios live in grouped `config/scenarios/NAME.yaml` files ([create a
world](../tutorials/create-a-world.md), [copy a city](../how-to/copy-a-city.md)).
A legacy `config/NAME.yaml` is accepted only when the grouped file is absent;
having both is an error.

### config/scenarios/dual_drone.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `air_targets.schema_version` | number; `1` | integer 1 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.duration_s` | number; `600.0` | seconds >0 fallback only; launcher --duration / world customData override | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_bank_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_pitch_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_min_airspeed_m_s` | number; `2.5` | m/s >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_diff_dt_s` | number; `0.001` | seconds >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].id` | string; `"wide_target"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].def` | string; `"DRONE_WIDE_TARGET"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].description` | string; `"A nearby lateral pass for the wide cameras (tower_a: cam1, cam2)."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.mode` | string; `"linear_pass"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.start_m` | array; `[24.0,-10.0,8.0]` | finite vec3 metres; distinct from end | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.end_m` | array; `[24.0,10.0,8.0]` | finite vec3 metres; distinct from start | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.speed_m_s` | number; `3.0` | m/s >0 average for eased legs | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.dwell_s` | number; `1.0` | seconds ≥0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].id` | string; `"narrow_target"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].def` | string; `"DRONE_NARROW_TARGET"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].description` | string; `"A distant, slower pass the other way for the narrow camera (tower_b: cam3)."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.mode` | string; `"linear_pass"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.start_m` | array; `[70.0,6.0,12.0]` | finite vec3 metres; distinct from end | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.end_m` | array; `[70.0,-6.0,12.0]` | finite vec3 metres; distinct from start | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.speed_m_s` | number; `1.5` | m/s >0 average for eased legs | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.dwell_s` | number; `2.0` | seconds ≥0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |

### config/scenarios/moving_cars.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `air_targets.schema_version` | number; `1` | integer 1 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.duration_s` | number; `1800.0` | seconds >0 fallback only; launcher --duration / world customData override | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_bank_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_pitch_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_min_airspeed_m_s` | number; `2.5` | m/s >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_diff_dt_s` | number; `0.001` | seconds >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].id` | string; `"city_target"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].def` | string; `"DRONE_CITY_TARGET"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].description` | string; `"Stationary airborne tracking reference above the road."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.mode` | string; `"hover"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.position_m` | array; `[-80.0,45.88,8.0]` | finite vec3 metres | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.bob_amplitude_m` | number; `0.0` | metres ≥0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.bob_period_s` | number; `8.0` | seconds >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `traffic.seed` | number; `12345` | positive integer deterministic SUMO seed | CITY | SumoInterface seed / step / maxVehicles / port applied automatically |
| `traffic.step_ms` | number; `200` | integer ms >0, multiple of simulation step | CITY | SumoInterface seed / step / maxVehicles / port applied automatically |
| `traffic.max_vehicles` | number; `10` | integer 1..contiguous world model-pool length; baseline cap 10 | CITY | SumoInterface seed / step / maxVehicles / port applied automatically |
| `traffic.traci_port` | number; `8873` | integer TCP 1..65535, must be free | CITY | SumoInterface seed / step / maxVehicles / port applied automatically |
| `pedestrians[0].name` | string; `"crossing_north"` | unique lowercase snake-case string | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[0].route` | string; `"crossing"` | string crossing or sidewalk; exactly two of six crossing | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[0].speed_m_s` | number; `1.2` | m/s finite 0.3..2 | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[0].waypoints_xy_m` | array; `[[-61.4608,56.5],[-61.4608,33.5]]` | list ≥2 [x,y] metres in [-200,200], closed adjacent segments ≥1 m | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[0].shirt_rgb` | array; `[0.8,0.14,0.12]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[0].pants_rgb` | array; `[0.12,0.15,0.3]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[1].name` | string; `"crossing_south"` | unique lowercase snake-case string | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[1].route` | string; `"crossing"` | string crossing or sidewalk; exactly two of six crossing | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[1].speed_m_s` | number; `1.1` | m/s finite 0.3..2 | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[1].waypoints_xy_m` | array; `[[33.5,-26.0],[56.5,-26.0]]` | list ≥2 [x,y] metres in [-200,200], closed adjacent segments ≥1 m | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[1].shirt_rgb` | array; `[0.95,0.7,0.08]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[1].pants_rgb` | array; `[0.2,0.2,0.22]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[2].name` | string; `"north_sidewalk"` | unique lowercase snake-case string | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[2].route` | string; `"sidewalk"` | string crossing or sidewalk; exactly two of six crossing | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[2].speed_m_s` | number; `1.15` | m/s finite 0.3..2 | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[2].waypoints_xy_m` | array; `[[-75.0,58.5],[-25.0,58.5]]` | list ≥2 [x,y] metres in [-200,200], closed adjacent segments ≥1 m | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[2].shirt_rgb` | array; `[0.13,0.45,0.82]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[2].pants_rgb` | array; `[0.18,0.2,0.25]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[3].name` | string; `"south_sidewalk"` | unique lowercase snake-case string | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[3].route` | string; `"sidewalk"` | string crossing or sidewalk; exactly two of six crossing | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[3].speed_m_s` | number; `1.0` | m/s finite 0.3..2 | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[3].waypoints_xy_m` | array; `[[-30.0,31.5],[20.0,31.5]]` | list ≥2 [x,y] metres in [-200,200], closed adjacent segments ≥1 m | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[3].shirt_rgb` | array; `[0.62,0.3,0.7]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[3].pants_rgb` | array; `[0.12,0.12,0.18]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[4].name` | string; `"west_sidewalk"` | unique lowercase snake-case string | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[4].route` | string; `"sidewalk"` | string crossing or sidewalk; exactly two of six crossing | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[4].speed_m_s` | number; `1.05` | m/s finite 0.3..2 | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[4].waypoints_xy_m` | array; `[[31.5,-50.0],[31.5,-5.0]]` | list ≥2 [x,y] metres in [-200,200], closed adjacent segments ≥1 m | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[4].shirt_rgb` | array; `[0.1,0.68,0.35]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[4].pants_rgb` | array; `[0.22,0.2,0.16]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[5].name` | string; `"east_sidewalk"` | unique lowercase snake-case string | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[5].route` | string; `"sidewalk"` | string crossing or sidewalk; exactly two of six crossing | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[5].speed_m_s` | number; `0.95` | m/s finite 0.3..2 | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[5].waypoints_xy_m` | array; `[[58.5,-45.0],[58.5,0.0]]` | list ≥2 [x,y] metres in [-200,200], closed adjacent segments ≥1 m | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[5].shirt_rgb` | array; `[0.82,0.33,0.16]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |
| `pedestrians[5].pants_rgb` | array; `[0.16,0.2,0.28]` | 3 numbers [0,1] RGB | CITY | generated Pedestrian translation z=1.27, controllerArgs trajectory/speed, colors; route is validation label |

### config/scenarios/multi_drone.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `air_targets.schema_version` | number; `1` | integer 1 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.duration_s` | number; `600.0` | seconds >0 fallback only; launcher --duration / world customData override | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_bank_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_pitch_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_min_airspeed_m_s` | number; `2.5` | m/s >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_diff_dt_s` | number; `0.001` | seconds >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].id` | string; `"loiter_slow"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].def` | string; `"DRONE_LOITER_SLOW"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].description` | string; `"Slow close circuit. Easy target and control case."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.mode` | string; `"orbit"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.center_m` | array; `[0.0,0.0,0.0]` | finite vec3 metres | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.radius_m` | number; `22.0` | metres >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.altitude_m` | number; `7.0` | metres >0 added to center.z | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.speed_m_s` | number; `3.5` | m/s >0 average for eased legs | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.direction` | string; `"ccw"` | cw or ccw | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.phase_deg` | number; `0.0` | finite degrees | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].id` | string; `"orbit_fast"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].def` | string; `"DRONE_ORBIT_FAST"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].description` | string; `"Fast banked circuit, counter-rotating against the slow one."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.mode` | string; `"orbit"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.center_m` | array; `[0.0,0.0,0.0]` | finite vec3 metres | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.radius_m` | number; `38.0` | metres >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.altitude_m` | number; `14.0` | metres >0 added to center.z | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.speed_m_s` | number; `16.0` | m/s >0 average for eased legs | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.direction` | string; `"cw"` | cw or ccw | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[1].motion.phase_deg` | number; `120.0` | finite degrees | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].id` | string; `"diver"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].def` | string; `"DRONE_DIVER"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].description` | string; `"Repeated fast dive at the tower and climb-out. Range 69 m -> 11 m."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.mode` | string; `"dive_run"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.perch_m` | array; `[55.0,-12.0,42.0]` | vec3 metres, z>pullout.z>0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.pullout_m` | array; `[10.0,-3.0,3.0]` | vec3 metres, 0<z<perch.z | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.dive_speed_m_s` | number; `25.0` | m/s >0 average | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.egress_speed_m_s` | number; `16.0` | m/s >0 average | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.hold_perch_s` | number; `2.5` | seconds ≥0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[2].motion.hold_pullout_s` | number; `1.0` | seconds ≥0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |

### config/scenarios/single_drone.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `air_targets.schema_version` | number; `1` | integer 1 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.duration_s` | number; `600.0` | seconds >0 fallback only; launcher --duration / world customData override | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_bank_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.max_pitch_deg` | number; `75.0` | degrees (0,90] | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_min_airspeed_m_s` | number; `2.5` | m/s >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.defaults.attitude_diff_dt_s` | number; `0.001` | seconds >0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].id` | string; `"single_target"` | unique nonempty string; prefer snake_case truth prefix | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].def` | string; `"DRONE_SINGLE_TARGET"` | unique nonempty string matching one top-level DEF | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].description` | string; `"One nearby lateral pass for basic tracker integration."` | string display label | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.mode` | string; `"linear_pass"` | supported enum; see scenario tutorial | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.start_m` | array; `[24.0,-10.0,8.0]` | finite vec3 metres; distinct from end | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.end_m` | array; `[24.0,10.0,8.0]` | finite vec3 metres; distinct from start | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.speed_m_s` | number; `3.0` | m/s >0 average for eased legs | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |
| `air_targets.fleet[0].motion.dwell_s` | number; `1.0` | seconds ≥0 | SC | target translation/rotation set automatically each tick; initial world pose is a separate mirror |

### config/sensors.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `cameras.cam1.id` | number; `1` | integer 1–3, unique; the camera's wire ID wherever it is mounted; camera `cam<id>` must have id `<id>` | LAY | — |
| `cameras.cam1.node_type` | string; `"Camera"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `cameras.cam1.frame` | string; `"sensor_head"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `cameras.cam1.resolution` | array; `[640,512]` | pixels [width,height]; frozen [640,512] only | A | cameraWidthPx / cameraHeightPx; checked, not applied |
| `cameras.cam1.output` | string; `"rgb"` | string rgb or grayscale_app_level; the camera's colour end to end (wire format, metadata pixel code, client decoding) | O | the Webots camera always renders colour; grayscale_app_level converts on the worker |
| `cameras.cam1.sampling_period_ms` | number; `40` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `cameras.cam1.fov_horizontal_deg.presets` | array; `[60,70,80]` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam1DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam1.fov_horizontal_deg.default` | number; `70` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam1DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam1.fov_horizontal_deg.min` | number; `50` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam1DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam1.fov_horizontal_deg.max` | number; `90` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam1DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam1.fov_commandable` | boolean; `true` | boolean; all three baseline true (gimbal state reports each active FOV); false needs `fixed` and no presets | F | Camera Zoom envelope, runtime policy |
| `cameras.cam1.mount.translation_m` | array; `[0.105,0.0,0.03]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `cameras.cam1.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `cameras.cam2.id` | number; `2` | integer 1–3, unique; the camera's wire ID wherever it is mounted; camera `cam<id>` must have id `<id>` | LAY | — |
| `cameras.cam2.node_type` | string; `"Camera"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `cameras.cam2.frame` | string; `"sensor_head"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `cameras.cam2.resolution` | array; `[640,512]` | pixels [width,height]; frozen [640,512] only | A | cameraWidthPx / cameraHeightPx; checked, not applied |
| `cameras.cam2.output` | string; `"grayscale_app_level"` | string rgb or grayscale_app_level; the camera's colour end to end (wire format, metadata pixel code, client decoding) | O | the Webots camera always renders colour; grayscale_app_level converts on the worker |
| `cameras.cam2.sampling_period_ms` | number; `40` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `cameras.cam2.fov_horizontal_deg.presets` | array; `[30,40,50]` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam2DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam2.fov_horizontal_deg.default` | number; `40` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam2DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam2.fov_horizontal_deg.min` | number; `25` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam2DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam2.fov_horizontal_deg.max` | number; `55` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam2DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam2.fov_commandable` | boolean; `true` | boolean; all three baseline true (gimbal state reports each active FOV); false needs `fixed` and no presets | F | Camera Zoom envelope, runtime policy |
| `cameras.cam2.mount.translation_m` | array; `[0.105,0.04,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `cameras.cam2.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `cameras.cam3.id` | number; `3` | integer 1–3, unique; the camera's wire ID wherever it is mounted; camera `cam<id>` must have id `<id>` | LAY | — |
| `cameras.cam3.node_type` | string; `"Camera"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `cameras.cam3.frame` | string; `"sensor_head"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `cameras.cam3.resolution` | array; `[640,512]` | pixels [width,height]; frozen [640,512] only | A | cameraWidthPx / cameraHeightPx; checked, not applied |
| `cameras.cam3.output` | string; `"grayscale_app_level"` | string rgb or grayscale_app_level; the camera's colour end to end (wire format, metadata pixel code, client decoding) | O | the Webots camera always renders colour; grayscale_app_level converts on the worker |
| `cameras.cam3.sampling_period_ms` | number; `40` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `cameras.cam3.fov_horizontal_deg.presets` | array; `[6,8,10]` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam3DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam3.fov_horizontal_deg.default` | number; `8` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam3DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam3.fov_horizontal_deg.min` | number; `5` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam3DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam3.fov_horizontal_deg.max` | number; `10` | degrees; 0<min<max, each preset/default/fixed within envelope; default in presets; Camera 3 approved 5..10 | F, GEO | cam3DefaultFovRad and Zoom min/max (rad), written by the launcher; initial setFov; presets have no field |
| `cameras.cam3.fov_commandable` | boolean; `true` | boolean; all three baseline true (gimbal state reports each active FOV); false needs `fixed` and no presets | F | Camera Zoom envelope, runtime policy |
| `cameras.cam3.mount.translation_m` | array; `[0.105,-0.04,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `cameras.cam3.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `imus.vehicle_imu.frame` | string; `"vehicle"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.sampling_period_ms` | number; `8` | ms; integer >0, multiple of selected step; baseline/profile mirrors required | A | device.enable(period), no static sampling field |
| `imus.vehicle_imu.components.vehicle_imu_inertial.node_type` | string; `"InertialUnit"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.components.vehicle_imu_inertial.units` | string; `"rad"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.components.vehicle_imu_gyro.node_type` | string; `"Gyro"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.components.vehicle_imu_gyro.units` | string; `"rad/s"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.components.vehicle_imu_accel.node_type` | string; `"Accelerometer"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.components.vehicle_imu_accel.units` | string; `"m/s^2"` | string frozen node_type/frame/units; mostly unchecked; IMU frame is stored, device types/names come from device_table | D | actual node type/name/parent; labels do not configure them |
| `imus.vehicle_imu.mount.translation_m` | array; `[0.0,0.0,0.34]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |
| `imus.vehicle_imu.mount.rotation_axis_angle` | array; `[0,0,1,0.0]` | metres vec3 / axis-angle [unit axis, radians]; finite, checked at preflight; preserve frame parent | GEO | see explicit mount table below |

### config/simulation.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `simulation.simulator` | string; `"Webots R2025a"` | string label used by tower status; eligibility comes from simulator_build | D | — |
| `simulation.simulator_build.policy` | string; `"minimum_commit"` | string; official/minimum_commit/R2025a fixed, repository owner/name, commits 40 lowercase hex; ancestry not hash/date order | B | actual installed build; separate .local receipt |
| `simulation.simulator_build.channel` | string; `"official"` | string; official/minimum_commit/R2025a fixed, repository owner/name, commits 40 lowercase hex; ancestry not hash/date order | B | actual installed build; separate .local receipt |
| `simulation.simulator_build.release_family` | string; `"R2025a"` | string; official/minimum_commit/R2025a fixed, repository owner/name, commits 40 lowercase hex; ancestry not hash/date order | B | actual installed build; separate .local receipt |
| `simulation.simulator_build.repository` | string; `"cyberbotics/webots"` | string; official/minimum_commit/R2025a fixed, repository owner/name, commits 40 lowercase hex; ancestry not hash/date order | B | actual installed build; separate .local receipt |
| `simulation.simulator_build.minimum_commit` | string; `"177f893596c338bec88095ecf6c513e3847b19f1"` | string; official/minimum_commit/R2025a fixed, repository owner/name, commits 40 lowercase hex; ancestry not hash/date order | B | actual installed build; separate .local receipt |
| `simulation.simulator_build.validated_commit` | string; `"177f893596c338bec88095ecf6c513e3847b19f1"` | string; official/minimum_commit/R2025a fixed, repository owner/name, commits 40 lowercase hex; ancestry not hash/date order | B | actual installed build; separate .local receipt |
| `simulation.coordinate_system` | string; `"ENU"` | string ENU/FLU declaration; frozen conventions, unchecked | D | WorldInfo.coordinateSystem ENU and actual node parents/rotations |
| `simulation.robot_frame` | string; `"FLU"` | string ENU/FLU declaration; frozen conventions, unchecked | D | WorldInfo.coordinateSystem ENU and actual node parents/rotations |
| `simulation.basic_time_step_ms` | number; `8` | ms positive integer; baseline 8, must match default profile and WorldInfo | A | temporary WorldInfo.basicTimeStep via selected profile |
| `simulation.random_seed` | number; `12345` | integer parsed; not used to seed current runtime | D | WorldInfo.randomSeed not set; traffic.seed is independent |
| `simulation.capacity_realtime_factor_min` | number; `1.0` | RTF ratio ≥1 baseline; declared capacity policy; measure sustained unpaced run | D | — |
| `simulation.realtime_pacing_target_factor` | number; `1.0` | RTF ratio fixed 1; no runtime speed multiplier is implemented | D | — |
| `simulation.realtime_pacing.implementation_status` | string; `"implemented"` | string implemented; descriptive label, no runtime switch | D | — |
| `simulation.realtime_pacing.webots_mode` | string; `"fast"` | string fast; descriptive, launcher hardcodes --mode=fast | D | — |
| `simulation.realtime_pacing.clock` | string; `"monotonic_ns"` | string monotonic_ns; descriptive, actual clock fixed in pacer | D | — |
| `simulation.realtime_pacing.deadline_model` | string; `"absolute_epoch_plus_step_index"` | string absolute_epoch_plus_step_index; descriptive, fixed algorithm | D | — |
| `simulation.realtime_pacing.step_period_ns` | number; `8000000` | ns integer >0, must equal baseline step in ns; selected profile overrides | W | — |
| `simulation.realtime_pacing.inhibit_desktop_idle_and_suspend` | boolean; `true` | boolean / descriptive policy; ordinary launcher does not execute desktop inhibition/restoration or startup guard; scorer does not consume approval flag | D | — |
| `simulation.realtime_pacing.restore_desktop_state_on_exit` | boolean; `true` | boolean / descriptive policy; ordinary launcher does not execute desktop inhibition/restoration or startup guard; scorer does not consume approval flag | D | — |
| `simulation.realtime_pacing.invalidate_large_overrun` | boolean; `true` | boolean declared; actual pacer always enforces configured overrun threshold | D | — |
| `simulation.realtime_pacing.wait_strategy` | string; `"sleep_then_spin"` | string sleep_then_spin or sleep_only | W | — |
| `simulation.realtime_pacing.spin_guard_ns` | number; `1000000` | ns integer 0≤guard<selected step | W | — |
| `simulation.realtime_pacing.max_catch_up_per_step_ns` | number; `0` | ns integer 0≤value<step; 0 disables limiting | W | — |
| `simulation.realtime_pacing.full_catch_up_threshold_ms` | number; `20` | ms ≥0; nonzero below invalidation when rate limiting | W | — |
| `simulation.realtime_pacing.large_overrun_invalidation_ms` | number; `250` | ms > selected step; PacerConfig validates converted ns | W | — |
| `simulation.realtime_pacing.interruption_recovery_limit` | number; `5` | integer ≥0; after an interruption the run stays invalidated but scene pacing re-anchors at the late step and continues (no catch-up burst); more than this many within the window ends recovery (validation runs stop, interactive runs continue unpaced); 0 stops on the first | W | — |
| `simulation.realtime_pacing.interruption_recovery_window_s` | number; `60` | wall seconds >0 when the limit is >0; trailing window for the limit | W | — |
| `simulation.realtime_pacing.startup_guard_band_s` | number; `5.0` | seconds ≥0 declared; ordinary launcher/city scorer do not apply a startup exclusion | D | — |
| `simulation.realtime_pacing.acceptance_limits_approved` | boolean; `true` | boolean / descriptive policy; ordinary launcher does not execute desktop inhibition/restoration or startup guard; scorer does not consume approval flag | S | — |
| `simulation.realtime_pacing.acceptance_limits.max_abs_cumulative_drift_ms` | number; `100.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.max_abs_drift_slope_ms_per_min` | number; `10.0` | ms/min ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.paced_realtime_factor_range` | array; `[0.999,1.001]` | fraction [0,1]; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.step_p99_jitter_ms` | number; `16.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.step_max_jitter_ms` | number; `40.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.sample_p99_jitter_ms` | number; `16.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.sample_max_jitter_ms` | number; `40.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.max_lateness_ms` | number; `40.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.acceptance_limits.max_missed_deadlines` | number; `0` | integer count ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.arrival_spacing.enforced` | boolean; `true` | boolean; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.arrival_spacing.min_arrival_interval_ms` | number; `4.0` | ms ≥0; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `simulation.realtime_pacing.arrival_spacing.max_stacked_pair_fraction` | number; `0.01` | fraction [0,1]; acceptance-test limits; not motion limits enforced by the loader | S | — |
| `timing_grid.base_rate_hz` | number; `125` | Hz for base_rate_hz, otherwise ms; baseline [125,8,8,40,40], periods cross-checked except base_rate_hz | D | sampling periods mirrored, not Webots field writes |
| `timing_grid.imu_period_ms` | number; `8` | Hz for base_rate_hz, otherwise ms; baseline [125,8,8,40,40], periods cross-checked except base_rate_hz | A | sampling periods mirrored, not Webots field writes |
| `timing_grid.position_sensor_period_ms` | number; `8` | Hz for base_rate_hz, otherwise ms; baseline [125,8,8,40,40], periods cross-checked except base_rate_hz | A | sampling periods mirrored, not Webots field writes |
| `timing_grid.camera_period_ms` | number; `40` | Hz for base_rate_hz, otherwise ms; baseline [125,8,8,40,40], periods cross-checked except base_rate_hz | A | sampling periods mirrored, not Webots field writes |
| `timing_grid.lrf_period_ms` | number; `40` | Hz for base_rate_hz, otherwise ms; baseline [125,8,8,40,40], periods cross-checked except base_rate_hz | A | sampling periods mirrored, not Webots field writes |

### config/timing_profiles.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `timing_profiles.default` | string; `"baseline_25fps"` | defined profile name; public launch default remains baseline_25fps | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.description` | string; `"Frozen 8 ms / 25 fps camera baseline"` | nonempty string label | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.basic_time_step_ms` | number; `8` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.camera_period_ms` | number; `40` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.imu_period_ms` | number; `8` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.position_sensor_period_ms` | number; `8` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.lrf_period_ms` | number; `40` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.realtime_pacing_step_period_ns` | number; `8000000` | integer ns >0 equal basic_time_step_ms×10⁶ | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.emitter_latency_steps` | number; `1` | integer steps >0 | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.baseline_25fps.emitter_min_spacing_ms` | number; `6.0` | ms >0, exactly .75×step | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.description` | string; `"Isolated opt-in 4 ms / 50 fps camera trial"` | nonempty string label | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.basic_time_step_ms` | number; `4` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.camera_period_ms` | number; `20` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.imu_period_ms` | number; `8` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.position_sensor_period_ms` | number; `8` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.lrf_period_ms` | number; `40` | positive integer ms; periods whole multiples of step; frozen baseline grid must match common files | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.realtime_pacing_step_period_ns` | number; `4000000` | integer ns >0 equal basic_time_step_ms×10⁶ | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.emitter_latency_steps` | number; `1` | integer steps >0 | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |
| `timing_profiles.profiles.camera_50fps.emitter_min_spacing_ms` | number; `3.0` | ms >0, exactly .75×step | TP | temporary basicTimeStep + both --timing-profile arguments; device enable periods |

### config/tracking_control.json

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `measurement_codec` | string; `"eom2"` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `gyro_initial_enabled` | boolean; `true` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `controller.class` | string; `"pid"` | built-in `pid` (`eo_tracking.pid:TrackingPid`) or `module:Class` naming a TrackController subclass; see track-controller.md | T | — |
| `controller.settings` | string; `"config/controllers/pid.json"` | project-relative JSON object passed to the controller as its own settings | T | — |
| `offset_step_px` | number; `2.0` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `offset_fast_step_px` | number; `16.0` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `offset_bound_fraction` | number; `0.25` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `max_measurement_age_s` | number; `0.16` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `max_feedforward_interval_s` | number; `0.16` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `max_feedforward_deg_s` | number; `180.0` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `gyro_history_capacity` | number; `64` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `gyro_max_gap_s` | number; `0.012` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `diagnostic_capacity` | number; `4096` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |

### config/controllers/pid.json

Settings of the default track controller (`eo_tracking.pid:TrackingPid`), selected by `controller` in config/tracking_control.json. The PID validates them itself: exact keys, finite nonnegative numbers, positive except `ki`, `kd` and `deadband_px`, and `max_rate_rad_s` within the motor rate envelope.

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `kp` | array; `[8.0,8.0]` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `ki` | array; `[0.4,0.4]` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `kd` | array; `[0.015,0.015]` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `integral_limit_rad_s` | number; `0.1` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `derivative_filter_s` | number; `0.04` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `feedforward_filter_s` | number; `0.08` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `max_rate_rad_s` | array; `[1.8,1.4]` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `max_acceleration_rad_s2` | array; `[30.0,24.0]` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `deadband_px` | number; `1.0` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |
| `jacobian_min_determinant` | number; `0.1` | see tracking-control.md §9 for this exact key; no competing gain/range definition | T | — |

### config/controllers/example_proportional.json

Settings of the teaching example `eo_tracking.example_controller:ProportionalController`.
It is used only when `controller` in config/tracking_control.json selects it; it is
not tuned for production.

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `gain_per_s` | array; `[4.0,4.0]` | 1/s, pan/tilt proportional gain on the predicted bearing error; positive finite | T | — |
| `max_rate_rad_s` | array; `[1.2,1.0]` | rad/s, pan/tilt output clamp; positive, within the motor rate envelope | T | — |
| `use_gyro` | boolean; `true` | propagate the measured bearing to now with the payload gyro when the measurement has gyro enabled | T | — |

### example_apps/tracker/config/tracker.yaml

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `tracker.interface_version` | string; `"eo-example-tracker-v1"` | nonempty string diagnostic identity | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.native.library_path` | optional string; omitted (this OS's `build/eo_net_bridge` library, as above) | path string; relative to root; must be this OS's library format | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.native.receive_buffer_bytes` | number; `4194304` | integer bytes >0 intended; int-coerced, OS clamp possible | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.native.receive_timeout_ms` | number; `100` | integer ms >0 intended; int-coerced | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.width_px` | number; `640` | integer pixels 640 baseline; loader casts, native geometry must match | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.height_px` | number; `512` | integer pixels 512 baseline; loader casts, native geometry must match | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.cam1.host` | string; `"127.0.0.1"` | string matching network outbound or inbound counterpart | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.cam1.port` | number; `5600` | integer matching corresponding network endpoint | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.cam2.host` | string; `"127.0.0.1"` | string matching network outbound or inbound counterpart | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.cam2.port` | number; `5602` | integer matching corresponding network endpoint | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.cam3.host` | string; `"127.0.0.1"` | string matching network outbound or inbound counterpart | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.video.cam3.port` | number; `5604` | integer matching corresponding network endpoint | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.initial_selected_camera` | number; `1` | integer 1..3 | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.acquisition_box_min_px` | number; `16` | positive even pixels; min≤initial≤max≤shorter image side | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.acquisition_box_max_px` | number; `480` | positive even pixels; min≤initial≤max≤shorter image side | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.acquisition_box_initial_px` | number; `96` | positive even pixels; min≤initial≤max≤shorter image side | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.acquisition_box_key_step_px` | number; `8` | positive even pixels | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.display_scale` | number; `1.0` | finite number >0 | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.ui.opencv_threads` | number; `1` | integer 1..4 | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.commands.host` | string; `"127.0.0.1"` | string matching network outbound or inbound counterpart | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.commands.port` | number; `5820` | integer matching corresponding network endpoint | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.safety.selected_video_stale_timeout_s` | number; `0.16` | seconds finite ≥3 camera periods and <gimbal timeout | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.tracking.algorithm` | string; `"csrt"` | csrt or kcf | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.tracking.box_min_size_px` | number; `16` | integer pixels >0 intended; only cast by loader | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.tracking.box_max_fraction` | number; `0.95` | fraction (0,1] intended; only cast by loader | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.payload_gyro.host` | string; `"127.0.0.1"` | string matching network outbound or inbound counterpart | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.payload_gyro.port` | number; `5710` | integer matching corresponding network endpoint | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.payload_gyro.initial_enabled` | boolean; `false` | boolean intended (loader coerces); UI's initial G indicator until the measurement app applies core gyro_initial_enabled | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.payload_gyro.buffer_capacity` | number; `64` | integer samples ≥2 | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.logging.event_log` | string; `"outputs/tracker/tracker_events.csv"` | path string; launcher overrides into unique output (measurement summary directory) | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |
| `tracker.logging.queue_capacity` | number; `4096` | integer rows >0 (operator station async event log) | APP | —; metadata ports/SSRC/PT/rates read from network/profile, not duplicated here |

## Mechanical and mount mirror table

Each field is in protos/EoSensorTower.proto (a JavaScript template: numbers stay
IS-linked, only names and the camera-slot flags are used by the template) and
protos/EoVehicleImu.proto. Rows marked GEO above, and the fields in the
mapping table below, are written into the run's world by the launcher from YAML
and must not be set in a world; the other fields can be explicitly overridden
on the world's node and are not generated from YAML.

| YAML path under tower_types.<type>.structure, towers.<tower>.mount or a sensor mount | Actual field(s) |
|---|---|
| towers.<tower>.mount.translation_m / rotation_axis_angle | translation / rotation (vehicle frame; for a tower fixed on another's base, its vehicle-frame home pose; for a riding tower, in the lower sensor head) |
| towers.<tower>.mount.parent: `<tower>/sensor_head` | the lower tower's headSlot holds this tower's node (launcher-filled) |
| tower_base.size_m / mast.size_m | towerBaseSize / mastSize (visuals only) |
| tower_base.mass_kg,inertia_matrix_kg_m2 / mast.mass_kg,inertia_matrix_kg_m2 | no Physics node; not applied |
| pan_body.size_m,mass_kg,inertia_matrix_kg_m2 | panBodySize, panBodyMassKg, panBodyInertiaMatrix |
| tilt_assembly.body_size_m,mass_kg,inertia_matrix_kg_m2 | tiltBodySize, tiltAssemblyMassKg, tiltAssemblyInertiaMatrix |
| tilt_assembly.sensor_head_size_m, sensor_head_translation_m | sensorHeadSize, sensorHeadTranslation |
| anchors.pan_m / tilt_m | panAnchor / tiltAnchor (also endpoint translations, not double offsets) |
| cameras.cam1/cam2/cam3.mount | cam1/2/3MountTranslation / MountRotation, local to SENSOR_HEAD |
| tower_types.<type>.sensors.payload_imu.mount | payloadImuMountTranslation / Rotation, local to SENSOR_HEAD |
| imus.vehicle_imu.mount | EoVehicleImu translation / rotation, vehicle frame |
| tower_types.<type>.damping.pan_damping / tilt_damping | panJointDampingNms / tiltJointDampingNms |
| tower_types.<type>.motors.pan_motor / tilt_motor max_torque_nm, max_velocity_rad_s | pan/tiltMotorMaxTorqueNm, pan/tiltMotorMaxVelocityRadS |
| cameras.camN.fov_horizontal_deg default (fixed for a fixed camera) / min / max | camNDefaultFovRad / camNMinFovRad / camNMaxFovRad (radians), slot N = the camera's id |
| towers.<tower>.cameras | cam1Present / cam2Present / cam3Present and camNName |
| towers.<tower>.port_block | devicePrefix ("" in block 0, else `<tower>/`) |
| tower_types.<type>.sensors.lrf_range.mount | lrfMountTranslation / Rotation, local to SENSOR_HEAD |

## Additional PROTO-only public fields

The following fields have no corresponding applied YAML setting. Reload Webots
after editing their world overrides. They affect physics, optics or device/frame
identity. Run the relevant tests and arrange a GUI check for spatial changes.
The ranges here describe this model and do not validate a production gimbal.
All SFString device-name fields are frozen; never rename them. Sizes and near/far
are metres >0 (near<far); mass kg >0; inertia kg·m² positive definite and physically
consistent; center of mass metres vec3; axis-angle unit axis/radians; torque N·m
>0; velocity rad/s >0; acceleration rad/s² ≥0 or Webots −1 unlimited. Joint stops
are radians ordered min<max or **both zero for unlimited**; damping N·m·s/rad ≥0.
Camera FOV radians 0<FOV<π within Zoom envelope; Camera 3 range 5°..10°.
LRF resolution metres >0, aperture radians >0; lookup rows [physical distance m,
reported value m, relative noise] ordered in distance, nonnegative noise. There
is no runtime noise calibration from YAML. Use the supplied defaults unless you
are validating a model change.

| Field | Webots type / source default | Consumer / validation |
|---|---|---|
| `towerName` | SFString; `"tower_a"` | identifies the node to the launcher and scene Supervisor; set in the world |
| `devicePrefix` | SFString; `""` | prepended to every device name by the template; written by the launcher |
| `translation` | SFVec3f; `0 0 0.28` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `rotation` | SFRotation; `0 0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `towerBaseSize` | SFVec3f; `0.25 0.20 0.04` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `mastSize` | SFVec3f; `0.05 0.05 0.28` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panBodySize` | SFVec3f; `0.14 0.14 0.05` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panBodyMassKg` | SFFloat; `1.50` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panBodyCenterOfMass` | MFVec3f; `[ 0 0 0.025 ]` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panBodyInertiaMatrix` | MFVec3f; `[ 0.008 0.008 0.010, 0 0 0 ]` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panAnchor` | SFVec3f; `0 0 0.305` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panAxis` | SFVec3f; `0 0 1` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panMinStopRad` | SFFloat; `-3.141592` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panMaxStopRad` | SFFloat; `3.141592` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panJointDampingNms` | SFFloat; `0.50` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panMotorName` | SFString; `"pan_motor"` | device name via discovery; frozen |
| `panPositionSensorName` | SFString; `"pan_position_sensor"` | device name via discovery; frozen |
| `panMotorMaxTorqueNm` | SFFloat; `20.0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panMotorMaxVelocityRadS` | SFFloat; `2.0944` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `panMotorAccelerationRadS2` | SFFloat; `-1.0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltBodySize` | SFVec3f; `0.10 0.10 0.08` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltAssemblyMassKg` | SFFloat; `2.00` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltAssemblyCenterOfMass` | MFVec3f; `[ 0.10 0 0 ]` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltAssemblyInertiaMatrix` | MFVec3f; `[ 0.010 0.015 0.018, 0 0 0 ]` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltAnchor` | SFVec3f; `0 0 0.05` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltAxis` | SFVec3f; `0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltMinStopRad` | SFFloat; `-1.047197551196598` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltMaxStopRad` | SFFloat; `1.047197551196598` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltJointDampingNms` | SFFloat; `0.50` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltMotorName` | SFString; `"tilt_motor"` | device name via discovery; frozen |
| `tiltPositionSensorName` | SFString; `"tilt_position_sensor"` | device name via discovery; frozen |
| `tiltMotorMaxTorqueNm` | SFFloat; `20.0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltMotorMaxVelocityRadS` | SFFloat; `1.5708` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `tiltMotorAccelerationRadS2` | SFFloat; `-1.0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `sensorHeadSize` | SFVec3f; `0.16 0.12 0.10` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `sensorHeadTranslation` | SFVec3f; `0.10 0 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam1MountTranslation` | SFVec3f; `0.105 0 0.03` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam1MountRotation` | SFRotation; `0 0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam2MountTranslation` | SFVec3f; `0.105 0.04 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam2MountRotation` | SFRotation; `0 0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam3MountTranslation` | SFVec3f; `0.105 -0.04 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam3MountRotation` | SFRotation; `0 0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `payloadImuMountTranslation` | SFVec3f; `0 0 0.04` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `payloadImuMountRotation` | SFRotation; `0 0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `lrfMountTranslation` | SFVec3f; `0.105 0 -0.03` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `lrfMountRotation` | SFRotation; `0 0 1 0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam1Present` / `cam2Present` / `cam3Present` | SFBool; `TRUE` | template: build the slot's Camera; written by the launcher |
| `cam1Name` | SFString; `"cam1"` | device name via discovery; frozen |
| `cam2Name` | SFString; `"cam2"` | device name via discovery; frozen |
| `cam3Name` | SFString; `"cam3"` | device name via discovery; frozen |
| `cameraWidthPx` | SFInt32; `640` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cameraHeightPx` | SFInt32; `512` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam1DefaultFovRad` | SFFloat; `1.2217304763960306` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam1MinFovRad` | SFFloat; `0.8726646259971648` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam1MaxFovRad` | SFFloat; `1.5707963267948966` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam2DefaultFovRad` | SFFloat; `0.6981317007977318` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam2MinFovRad` | SFFloat; `0.4363323129985824` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam2MaxFovRad` | SFFloat; `0.9599310885968813` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam3DefaultFovRad` | SFFloat; `0.13962634015954636` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam3MinFovRad` | SFFloat; `0.08726646259971647` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cam3MaxFovRad` | SFFloat; `0.17453292519943295` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cameraNearM` | SFFloat; `0.01` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cameraFarM` | SFFloat; `2000.0` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `cameraAntiAliasing` | SFBool; `FALSE` | Camera antiAliasing; built-in worlds override TRUE |
| `payloadInertialName` | SFString; `"payload_imu_inertial"` | device name via discovery; frozen |
| `payloadGyroName` | SFString; `"payload_imu_gyro"` | device name via discovery; frozen |
| `payloadAccelName` | SFString; `"payload_imu_accel"` | device name via discovery; frozen |
| `lrfName` | SFString; `"lrf_range"` | device name via discovery; frozen |
| `lrfResolutionM` | SFFloat; `0.05` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `lrfApertureRad` | SFFloat; `0.01` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |
| `lrfLookupTable` | MFVec3f; `[ 0 0 0, 2000 2000 0 ]` | PROTO IS binding → actual Webots node; mechanical/mount mapping above |

EoVehicleImu (one per world, `DEF EO_VEHICLE_IMU`, in the vehicle's extensionSlot):

| Field | Webots type / source default | Consumer / validation |
|---|---|---|
| `translation` | SFVec3f; `0 0 0.34` | written by the launcher from imus.vehicle_imu.mount (vehicle frame) |
| `rotation` | SFRotation; `0 0 1 0` | written by the launcher from imus.vehicle_imu.mount |
| `inertialName` | SFString; `"vehicle_imu_inertial"` | device name via discovery; frozen |
| `gyroName` | SFString; `"vehicle_imu_gyro"` | device name via discovery; frozen |
| `accelName` | SFString; `"vehicle_imu_accel"` | device name via discovery; frozen |

Follow [change and restore configuration](../how-to/change-configuration.md) to
check that an edit takes effect and restore the original files afterward.

### config/assets.json

Startup dependency probes; see [asset checking](../how-to/check-world-assets.md).

| Key | Type; default | Units / valid domain | Application | Webots mirror |
|---|---|---|---|---|
| `schema_version` | integer; `1` | exactly 1 | ASSET: asset-check configuration format | —; strict loader |
| `network_timeout_s` | number; `6.0` | seconds, finite (0, 30] | ASSET: per-operation HTTP timeout; standalone --timeout overrides it | —; no simulation timing effect |
