# From an image to physical movement

```mermaid
flowchart LR
  A[Three cameras] --> B[Bounded emitter and network workers]
  B --> C[RTP frames and capture metadata]
  C --> D[External appearance or manual pixel input]
  G[Payload gyro] --> D
  D --> E[EOM2 bearing and optional LOS feedforward]
  E --> F[Shared validation and authority]
  F --> H[Age projection, offset residual and PID]
  G --> H
  H --> I[Rate safety and physical motors]
  J[OP1 manual control and STOP] --> F
```

The external client reconstructs a complete frame and joins its sidecar by
camera/SSRC/RTP timestamp. It supplies a selected target's image location; the
rig does no target selection. Pixels become angular bearing using that frame's
actual FOV. Optional feedforward estimates LOS motion after measured camera
rotation is removed. Capture time and source frame sequence travel unchanged
in EOM2; UDP arrival time is not capture time.

Shared `eo_tracking` checks schema, forward geometry, freshness, replay and
authority, then compensates measurement age and camera/vehicle rotation when
gyro is enabled/covered. It subtracts persistent image offsets, applies PID/FF,
projects to joint rates and passes them to motor safety and physics. Appearance
processing runs in the external client. A client never calculates or sends
joint-rate demands itself: the tower owns the control loop, and rig authority
and safety apply to everything it commands.

The [tracking reference](../reference/tracking-control.md) defines actual API,
math, settings and reset/failure behavior. The [measurement tutorial](../tutorials/measurement-control.md)
deliberately uses a synthetic fixed pixel input to explain the interface; it
does not follow an object. The [optional tracker](../tutorials/example-tracker.md)
uses CSRT/KCF appearance processing as a separate process. Neither uses Supervisor
truth. Ground-truth tracking-error reporting remains deferred.
