# Operator station example

This optional app combines the [manual console](../manual_control/README.md) and
the [measurement tracker](../tracker/README.md) in one process. The terminal takes
every command and shows simulator status; a window shows the selected camera with
its symbology. It sends the same OP1 requests and EOM2 measurements as the two
separate apps, so the simulator keeps authority, validation, timeout/decay and
safety. Appearance tracking is the unchanged OpenCV CSRT/KCF tracker; nothing
selects targets automatically.

It uses the tracker's optional extra. Complete the base
[installation](../../docs/getting-started/installation.md), including the native
bridge build, then install the extra into the same `.venv`. A checkout that was
installed before this app existed must re-run the same command so the editable
install maps the new `operator_station` package:

```shell
python -m pip install -e ".[tracker]"
python scripts/preflight.py station
```

Use the source root in each terminal and run one simulator at a time:

```shell
# Terminal 1
python scripts/run_example.py single_drone
# Terminal 2: commands and status
python scripts/run_operator_station.py
```

Terminal 2 needs an interactive stdin TTY and a desktop display. Keep it focused
while operating: the video window accepts only the safety keys, Space/Esc for
STOP and Q for STOP and exit, so a STOP pressed while watching video is never
lost to focus. Closing the window also requests STOP and exits.

| Keys | Action |
|---|---|
| Arrows or I/J/K/L; Shift for large | Manual: finite head nudge. Tracker: persistent image offset |
| W/A/S/D; Shift for fast | Bounded vehicle drive/turn pulse |
| 1 / 2 / 3 | Select the camera that is viewed, tracked and zoomed; clears the track. A camera the tower does not carry is refused |
| + / - | Slew the selected camera's FOV; refused on a fixed camera (Camera 3 as shipped) |
| Enter | Acquire the centred acquisition box |
| Backspace | Clear the track |
| [ / ] | Shrink / grow the acquisition box; clears the track |
| Tab | Switch CSRT / KCF; clears the track |
| G | Gyro feedforward on/off |
| C / R | Centre the head / reset the image offset |
| M / T | Explicit Manual / Tracker authority selection |
| Space / Esc / Q | STOP (also clears the track); Q also exits |
| 5 / X | Freeze head (the track is kept) / halt vehicle |

Every key the manual console binds keeps its meaning, with one exception: 1 and
2 also switch the video and clear the track. The tracker's keys moved to keys the
console leaves free: Enter acquires (Space is STOP here), [ ] size the box
(+/- zoom), Backspace clears (X halts the vehicle) and Tab switches the algorithm.
Uppercase letters always give the fast or large tier; Shift+arrow does too in
terminals that report it.

Measurement mode normally acquires Tracker authority automatically on a valid
fresh acquisition; clear/loss returns Manual, exactly as with the separate apps.
A manual nudge, centre, M/T, freeze or STOP is a barrier to automatic
reacquisition: press Enter to reacquire, or T for explicit Tracker authority.

The window draws the acquisition box (amber), the boresight cross, the tracked
box (green) and, when an image offset is set, a diamond at boresight plus offset:
where the tower holds a tracked target. Its top strip names the camera,
algorithm, box size, track state, gyro and authority (MANUAL, TRACKER or LINK
LOST). The terminal shows the manual console's status rows plus three station
rows: the laser rangefinder, then camera, algorithm, box, gyro and track state,
then EOM2, feedforward, invalidation and send-drop counts.

The LRF row is the latest range from port 5712, for example
`LRF      range 152.35 m | fresh 0.02s | rx 1250 | gaps 0 | bad 0`. A reading at
the configured maximum (2000 m) is the lookup table's no-hit value, so it reads
`no return`; a value outside the configured envelope reads `OUT OF RANGE`, and
no reading for five sample periods marks it `STALE`. `rx`, `gaps` and `bad` count
received samples, sequence gaps and datagrams that are not valid EOT1 LRF
samples, and the row names the last decode error while no reading has arrived.
The row says so when the stream is disabled in `config/network.yaml`. The
no-return limit is the LRF maximum from the tower type in `config/towers.yaml`.

## Laser mark and geometry

The window marks where the laser lands: a magenta ringed cross labelled with
the range on a hit, a hollow grey ring for no return (the beam's direction at
infinity) and a red ring when the range is stale. The station computes it from
the **sensor_geometry** stream (port 5715): the simulator publishes the tower's
frame tree, the station composes the LRF and selected-camera frames, places the
hit at the live range along the LRF axis and projects it with that camera's live
FOV from its metadata. Mounts are never copied into the station, so changing the
structure in `config/towers.yaml` or `config/sensors.yaml` moves the mark with no
client change. Until geometry, the camera FOV or a range arrives, the window
says which it is waiting for, and the CLIENT row shows the geometry version and
frame count. Beyond a few metres the laser sits on the boresight cross on the
wide cameras; on Camera 3 the mount offset is visible.

While tracking, a red banner and a terminal warning appear when the laser mark
is outside the tracked box, because the range is then not the target's. When an
image offset is set it says so (`offset set: laser off target (R zeroes it)`):
the tower holds the target on the offset diamond, not on the laser. Zero the
offset with R, or use Camera 3, to range a small target.

LRF and geometry are decoded with the telemetry protocol the simulator uses
(`network.protocol` in `config/network.yaml`, or `EO_NETWORK_PROTOCOL`). A custom
codec that changes either message's layout and implements the matching
`decode` reaches the station with no station change; see the
[codec API](../../docs/reference/codec-api.md). Preflight refuses a protocol
without `decode`.

The station binds the tracker's video, metadata and payload-IMU ports plus the
LRF (5712) and geometry (5715) ports and sends to the OP1 port, so do not run it alongside the separate
tracker, `manual_console.py` or a monitor that binds those telemetry ports. Two OP1 consoles at once do not work: the simulator only
accepts sequence numbers above the last one it saw, and each console's numbers
start from its own launch time.

`--config PATH`, `--tracker csrt|kcf`, `--timing-profile PROFILE` and
`--output NEW_DIR` match the tracker launcher. Use the simulator's timing
profile. Each run creates a new directory under `outputs/` (or `--output`, which
refuses existing paths) containing:

- `run.json`: OpenCV version, interfaces, endpoints and options;
- `config.yaml`: the tracker configuration used;
- `station_events.csv`: a timeline of key presses, track state changes with
  their reason, authority changes reported by the simulator and link loss or
  recovery, geometry versions and laser on/off-target changes, each with wall
  and simulation time and the latest LRF range;
- `measurement_summary.json`: the tracker's measurement counters plus
  acquisitions, losses, operator stops, whether the link connected, whether
  Tracker authority was seen, the telemetry protocol, the LRF receive counters
  and last range, and the geometry version and frames received.

For an unattended check, `--headless-seconds N` opens no window and reads no
keys: it acquires the centred box on the first selected frame, runs N wall
seconds, then clears the track, requests STOP and exits. It needs no display.
It checks transport, measurement acceptance and authority, not that the box
holds the intended target: in `single_drone` at the home pose the drone is not in
camera 1's centred box, so the station tracks scenery.
`tools/validation/run_tracking_smoke.py` aims camera 3 at the drone first
([debug tracking](../../docs/how-to/debug-tracking.md#real-run-smoke)).

With more than one tower, `--tower NAME` picks the tower to operate: its
cameras, its OP1 and tracker ports and its LRF stream follow its port block.
`initial_selected_camera` must be one of that tower's cameras
([run two towers](../../docs/how-to/use-two-towers.md)). The laser mark uses
that tower's frames (`tower_b/cam3`, `tower_b/lrf_range`). Geometry has one
port for every tower, so when another station already holds 5715 the station
says so and runs without the laser mark.

`app.py` wires the loop, `station.py` maps keys and records events, `session.py`
is the measurement loop of `tracker/measurement_app.py` as an object, `keys.py`
holds the key map, `telemetry_receiver.py` decodes LRF and geometry with the
configured codec on their own threads, `laser.py` projects the laser from the
frame tree and `symbology.py` draws the window. Receivers, the OpenCV
tracker and the console's key reader, OP1 client and status display are reused
from the other two apps. Shared authority, offsets and PID stay in `eo_operator`
and `eo_tracking`. Validate with
`python -m unittest discover -s tests -p test_operator_station.py -v` and a live
simulator check. See [example apps](../README.md) for process/port ownership.
