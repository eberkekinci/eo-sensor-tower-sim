# Write a custom track controller

The tower turns tracker measurements into joint rates with a track controller.
This guide replaces the default PID with your own class, runs it, compares it
with the default and switches back. You only edit configuration; project source
files stay unchanged. The [track controller API](../reference/track-controller.md)
defines every field, the call timing, reset events and fault handling.

Finish [base installation](../getting-started/installation.md) first. Run the
commands from the source directory with this checkout's `.venv` active (or call
`.venv/bin/python` on Ubuntu, `.venv\Scripts\python` on Windows, instead of `python`).

## 1. Write the class in your own package

Keep your code outside the checkout so updates never touch it, for example in
`~/my-controllers`:

```text
my-controllers/
├── pyproject.toml
└── my_controllers/
    ├── __init__.py        (empty)
    └── bearing.py
```

`pyproject.toml`:

```toml
[build-system]
requires = ["setuptools>=64"]
build-backend = "setuptools.build_meta"

[project]
name = "my-controllers"
version = "0.1.0"
```

`my_controllers/bearing.py`, a proportional controller on the measured bearing:

```python
import math
from eo_tracking.controller import ControllerStatus, TrackController


class BearingP(TrackController):
    def __init__(self, setup):
        super().__init__(setup)
        self.gain = float(setup.settings["gain_per_s"])
        self.cap = float(setup.settings["max_rate_rad_s"])
        if not 0 < self.gain < 50 or not 0 < self.cap <= min(setup.motor_max_rate_rad_s):
            raise ValueError("gain_per_s must be in (0, 50); max_rate_rad_s within the motors")
        self.error = (0.0, 0.0)

    def update(self, inp):
        m = inp.measurement
        bearing = self.angles_from_ray(self.ray_from_angles(
            math.radians(m.position_error_x), math.radians(m.position_error_y)))
        self.error = tuple(b - d for b, d in zip(bearing, inp.desired_angles_rad))
        demand = tuple(-self.gain * e for e in self.error)       # image-angle rates
        jacobian = self.joint_jacobian(self.ray_from_angles(*bearing), inp.joint_positions_rad[1])
        rates = self.solve_rates(jacobian, demand, 0.1)          # ValueError if singular
        return tuple(max(-self.cap, min(self.cap, r)) for r in rates)

    def reset(self, event):
        self.error = (0.0, 0.0)

    def status(self):
        return ControllerStatus(self.error, False)
```

It ignores measurement age, gyro and feedforward, so it lags a moving target.
`src/eo_tracking/example_controller.py` adds gyro propagation and feedforward in
about the same length; the default PID in `src/eo_tracking/pid.py` is the full
version. `update` runs every 8 ms on the simulation thread: keep it fast and
never block, write files or use the network there.

Install the package into this checkout's environment, so both the launcher and
the tower's Webots process can import it. Use your package's real path (on
Windows, for example `%USERPROFILE%\my-controllers`):

```shell
python -m pip install -e ~/my-controllers
python -c "import my_controllers.bearing"
```

## 2. Add a settings file

The settings path is relative to the source directory. Create
`config/controllers/bearing_p.json`:

```json
{"gain_per_s": 3.0, "max_rate_rad_s": 1.0}
```

Your class receives this object as `setup.settings` and validates it.

## 3. Select the class

Keep a copy of the original, then edit `config/tracking_control.json`:

```shell
python -c "import pathlib, shutil; pathlib.Path('outputs').mkdir(exist_ok=True); shutil.copyfile('config/tracking_control.json', 'outputs/tracking_control.backup.json')"
```

```json
"controller": {"class": "my_controllers.bearing:BearingP",
               "settings": "config/controllers/bearing_p.json"}
```

Check it before starting Webots. The preflight imports and constructs your class:

```shell
python scripts/preflight.py run single_drone
```

A typo in the module, a class that does not subclass `TrackController`, a missing
settings file or a `ValueError` from your constructor fails here with a message.

## 4. Run it

Start the simulator and the operator station as in
[operate the tower](../tutorials/operate-the-tower.md), or unattended:

```shell
python scripts/run_example.py single_drone --headless --quit --duration 40 --output outputs/bearing_p_1
python scripts/run_operator_station.py --headless-seconds 30 --output outputs/bearing_p_1_station
```

Start the operator station in a second terminal after the simulator reports it
is running. The simulator's startup line ends with
`track controller my_controllers.bearing:BearingP`. The OP1 status field
`controller` carries the same name, and the manual console's ERROR row shows
`BearingP` with its saturation flag (`--` when `status()` returns None).

If your controller raises, returns NaN, a wrong shape or a rate outside the motor
range, the tower stops, posts a notice and counts it (`controller_errors` or
`controller_output_refused`; a `ValueError` counts as `projection_unavailable`).
The simulator keeps running. The counters are in `operator/operator_summary.json`.

## 5. Compare with the default

Run the same commands with the default controller and new output directories
(restore the `controller` block to `{"class": "pid", "settings": "config/controllers/pid.json"}`).
Then compare per run:

| Evidence | File |
|---|---|
| `tracker_applied`, `projection_unavailable`, `tracking_expired`, `controller_errors`, `controller_output_refused` | `operator/operator_summary.json` |
| Residual and saturation per step (`error_rad`, `saturated`) | `operator/tracking_pid.json` |
| Tower work per physics step (`controller_work_ms`) and pacing | `operator/controller_steps.csv`, `pacing.csv` |

Live runs are not bit-reproducible, so compare trends, not single values, and
repeat each run. `error_rad` is the image residual your controller reports, not
ground truth. [Record and check outputs](validate-and-record-a-run.md) lists the
other run files.

For repeatable checks, drive your class directly with `ControlInput` values in a
unit test. `tests/test_example_controller.py` closes the loop on an ideal plant
and swaps the example in through the tower; copy its pattern.

## 6. Switch back

```shell
python -c "import shutil; shutil.copyfile('outputs/tracking_control.backup.json', 'config/tracking_control.json')"
python scripts/preflight.py run single_drone
```

Your package and settings file can stay installed; only the `controller` block
selects which class runs.
