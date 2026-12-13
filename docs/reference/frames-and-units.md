# Frames, devices and units

This page defines the device frames, mounting relationships and sign conventions.
World is ENU (+X east,+Y north,+Z up); vehicle is FLU (+X forward,+Y left,+Z up).
All rotations use radians unless a field explicitly says degrees.

| Frame | Parent | Axes / zero / transform |
|---|---|---|
| vehicle | world | vehicle pose; world-dependent placement |
| tower_base | vehicle | the tower's mount (config/towers.yaml); default identity rotation, translation (0,0,0.28) m |
| pan | tower_base | rotation about +Z at anchor (0,0,0.305) m; zero forward, + left |
| tilt | pan | rotation about +Y at anchor (0,0,0.05) m; zero horizontal, + down |
| sensor_head | tilt assembly | identity rotation, translation (0.10,0,0) m within tilt body |
| cameras / LRF / payload IMU | sensor_head | of the tower that carries them; identity rotations below; move with both joints |
| vehicle IMU | vehicle | rigid; moves with vehicle, independently of gimbal |

The anchors locate joint centers in the preceding body; they are not additional
translations to apply twice. Every tower has this chain. `config/towers.yaml`
(tower mount, anchors, axes, sensor head, head-sensor mounts) and
`config/sensors.yaml` (camera catalog and mounts, vehicle IMU) own this structure:
`scripts/run_example.py` writes it into each EoSensorTower and the EoVehicleImu of the world it
runs, the scene Supervisor stops a run whose world differs, and the simulator
publishes the same frame tree on the **sensor_geometry** stream
([protocol](protocols.md#sensor-geometry)). Clients should read that stream
instead of copying the numbers below, which are the shipped defaults.

Frame and device names below are those of a tower in port block 0 (the default
single tower) and are fixed. A camera's device and frame name is its catalog
name; only the cameras on a tower exist in the world and in the frame tree.

| Device name (fixed) | Type | Frame; parent-to-child mount translation m |
|---|---|---|
| cam1 | Camera | sensor_head; (0.105,0,0.03) |
| cam2 | Camera | sensor_head; (0.105,0.04,0) |
| cam3 | Camera | sensor_head; (0.105,-0.04,0) |
| payload_imu_inertial / payload_imu_gyro / payload_imu_accel | InertialUnit / Gyro / Accelerometer | sensor_head; (0,0,0.04) |
| vehicle_imu_inertial / vehicle_imu_gyro / vehicle_imu_accel | InertialUnit / Gyro / Accelerometer | vehicle; (0,0,0.34) |
| lrf_range | laser DistanceSensor | sensor_head; (0.105,0,-0.03) |
| pan_position_sensor / pan_motor | PositionSensor / RotationalMotor | pan joint |
| tilt_position_sensor / tilt_motor | PositionSensor / RotationalMotor | tilt joint |

The rigid vehicle IMU is its own EoVehicleImu node in the vehicle's
extensionSlot, shared by every tower; its mount is the vehicle-relative 0.34 m above.
All listed sensor mount rotations are parent-to-child identity axis-angle
(0,0,1,0). Device lookup constants live in `eo_acquisition.device_table`.
## More than one tower

A tower in port block k > 0 prefixes its frame and device names with `<tower>/`
(`tower_b/sensor_head`, `tower_b/pan_motor`, `tower_b/cam3`); the first tower
keeps the plain names above. Each tower's sensor_geometry, on its own port
block, carries its frames, the frames up its chain to `vehicle` and
`vehicle_imu`. A tower's `tower_base` hangs from its mount parent:

- `vehicle`, for a tower on the vehicle;
- the lower tower's `tower_base`, for a tower fixed on it (static to the vehicle);
- the lower tower's `sensor_head`, for a tower riding it: its chain to the
  vehicle runs through the lower tower's `tilt` and `pan` joints.

Each joint turns by the angle on its own tower's pan_tilt_state (tower_b's on
tower_b's port), and each encoder reports only its own joint. To place a riding
tower's camera in the vehicle frame, compose up the parents with both towers'
angles. Its payload gyro measures the head's real rotation, which includes the
lower tower's motion. The simulator does not undo that motion; a client that
wants the upper camera still commands the upper joints itself.

## Boresight and pixels

Camera/LRF boresight is **local +X**, image right is -Y, image down is -Z.
Camera planes share orientation but have distinct origins: finite-range parallax
exists. Do not use vehicle gyro directly as camera gyro or treat cameras as one
optical center. Payload angular rates align with camera axes at these mounts.

For a square-pixel 640 × 512 pinhole camera, actual horizontal FOV H gives
`f=640/(2*tan(H/2))`, `cx=320`, `cy=256`. Pixel coordinates u,v increase right,
down from the top left. Angular bearings are
`x=atan((u-cx)/f)`, `y=atan((v-cy)/f)`, with ray `(1,-tan(x),-tan(y))`.
They are independent projected angles, not a spherical azimuth/elevation pair.
EOM2 sends them in **degrees**; FOV stays **radians**. At H=70°,
center (320,256) → (0°,0°); right edge coordinate (640,256) → (+35°,0°);
(320,512) → (0°,+atan(0.8*tan(35°))) ≈ (0°,+29.26°).
Coordinate 640/512 describes the image boundary, not a valid pixel index.

At zero tilt near center, an object right of center requires negative pan
(head right); an object below center requires positive tilt (head down).
Gyro +z camera rotation makes a stationary scene move right; +y camera rotation
makes it move up. Off-center rays / tilted joints require the actual Jacobian,
not permanent independent signs. See [shared tracking](tracking-control.md).

Samples, commands and truth use simulation time. IMU orientations/joint angles
are rad, gyro and motor rates rad/s, acceleration m/s², LRF m, EOM2 errors deg,
feedforward deg/s, manual status angles/rates deg and deg/s. Ground-truth
tracking error is offline ([tracking debug](tracking-debug.md#analysis)); `target_deg`
is a transient manual nudge destination. The [protocol reference](protocols.md) defines the wire types.
