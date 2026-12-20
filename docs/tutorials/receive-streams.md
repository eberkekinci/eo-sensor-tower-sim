# Receive complete frames and telemetry

Finish [base installation](../getting-started/installation.md), including
configure and the native build. OpenCV is **not** required. Open both terminals
at the source directory and use its `python`. Close any tracker or
monitor you started: this receiver uses all video ports and all eight non-video
output ports in the [endpoint table](../reference/protocols.md). It sends no
movement commands. If someone else is using a port, coordinate with them before
starting the receiver.

Terminal 1, start the consumer before the rig, with a new output name:

```shell
python examples/receive_streams.py --output outputs/receive_NEW --expected-sim-duration 8 --timeout 40
```

Wait for `READY`. Terminal 2, promptly start the full baseline:

```shell
python scripts/run_example.py single_drone --headless --quit --duration 8 --output outputs/receive_rig_NEW
```

Expected: both exit 0. Receiver `summary.json` reports every check true,
matched_frames 200 for each camera, 200 metadata/LRF each, 1,000 per IMU/joint/
gimbal stream, no cadence/sequence/identity/decoder errors and no native packet/
frame loss. `udp_errors` may include idle native receive timeouts before launch;
inspect actual loss/incomplete counters separately. Any missing sidecar, wrong
FOV/SSRC/PT, incomplete frame, sequence gap or nonneutral mono chroma makes this
check fail.
The rig's queues/senders must have no drops/errors and clean shutdown. This is
an eight-second integration smoke, not a long pacing/capacity gate.

The consumer reuses `tracker.video_receiver.VideoReceiverWorker`, which imports
NumPy/config/native transport without importing cv2 or appearance/UI code.
Native calls release the GIL. Its capacity-one frame slots and the snippet's
128-entry pending joins are bounded. A slow consumer can drop old complete
frames; the snippet counts that and fails instead of silently calling it complete.

`outputs/receive_NEW/samples.csv` contains stream, seq, simulation ns, RTP ticks
and decoded values for **all non-video samples**. `camera1/2/3.yuyv` each stores
the first matched complete 655,360-byte frame; adjacent JSON stores source frame
sequence, timestamp, camera, actual FOV, SSRC/PT and geometry. To examine luma:

```shell
python - <<'PY'
import json, numpy as np
from pathlib import Path
root = Path('outputs/receive_NEW')
image = np.fromfile(root/'camera2.yuyv', dtype=np.uint8).reshape(512,640,2)
meta = json.loads((root/'camera2.json').read_text())
print(image[:,:,0].shape, meta['seq'], meta['sim_time_ns'], meta['active_fov_rad'])
assert (image[:,:,1] == 128).all()
PY
```

Expected shape (512,640), capture time 40,000,000 ns, seq 0, Camera 2 actual FOV
about 0.69813 rad at startup. Image luma is full-range; see the
[pixel layout and bounded join](../reference/protocols.md#video-and-matched-frame-metadata).
Never match on nearest arrival time or order wrapped timestamps numerically.

Both commands terminate after their finite work; no config changed. For early
exit use Ctrl+C in the receiver and then the owned launcher. Preserve incomplete
outputs as failed evidence and choose fresh names for retry. Missing native
library → rerun build; no data → inspect rig webots.log, endpoints and the process using each port;
late start/timeout → start receiver first and allow startup time. The same command
works with multi_drone/moving_cars (city needs SUMO). Run scenes serially.

With more than one tower ([run two towers](../how-to/use-two-towers.md)), each further tower's
telemetry (payload IMU, LRF, pan/tilt and gimbal state) arrives on its own port
block (block k adds k × 1000). Cameras keep their ports on whichever tower
carries them. Each further tower's block also gets the vehicle IMU (an
identical copy) and sensor geometry with that tower's own frames (tower_b: 6711
and 6715).
