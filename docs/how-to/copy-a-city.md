# Copy the supported city scene

Complete [installation](../getting-started/installation.md), including optional
SUMO/sumo-tools, and stop owned simulators/receivers. In every terminal use the
source root and `python`. Copy the supported stock layout without
forking its controllers; use a new destination and preserve any existing one:

```shell
python -c "from pathlib import Path; taken = [p for p in ('worlds/my_city.wbt', 'config/scenarios/my_city.yaml', 'config/my_city.yaml') if Path(p).exists()]; raise SystemExit(f'Already exists: {taken}' if taken else 0)"
cp worlds/moving_cars.wbt worlds/my_city.wbt
cp config/scenarios/moving_cars.yaml config/scenarios/my_city.yaml
```

These commands are the same in bash and PowerShell. Run them one at a time.
If the first command fails, stop and choose an unused name; do not overwrite.
In worlds/my_city.wbt change only `--example=moving_cars` to `--example=my_city`
and `--scenario=moving_cars` to `--scenario=my_city`. Keep model DEFs, provenance,
the single SumoInterface, its stock `city_net` path, the contiguous 30-slot pool
and the generated pedestrian block markers. The marker's historical config path
is a delimiter, not the loader's selected path. Do not edit or duplicate it.

Preflight selects city initialization from declarations, never the filename.
traffic + pedestrians in the selected YAML and SumoInterface + generated block
in the world must all be present. Partial copies, mismatched controller names,
missing DEFs or a different network fail; this does not support arbitrary SUMO
road graphs. A copied drone scene needs its two arguments updated in the same way.

```shell
python scripts/preflight.py run my_city
python -m unittest discover -s tests -v
```

Expect preflight success including SUMO/network/TraCI prerequisites. To prove
the selected YAML is applied, set traffic.seed to 7, traffic.step_ms to 40,
traffic.max_vehicles to 5 and traffic.traci_port to 8874. Set the first pedestrian
speed_m_s to 1.5. Keep its route/poses/colors unchanged. These are local trial
values for this example. Keep backups and restore the original values after
inspection. No built-in world/config changes are needed. Ports must be free.

Terminal 2, receiver first:

```shell
python examples/receive_streams.py --expected-sim-duration 32 --timeout 90 --output outputs/my_city_receive_01
```

After READY, Terminal 1:

```shell
python scripts/run_example.py my_city --truth --duration 32 --quit --output outputs/my_city_run_01
```

Prediction before inspection: connected-lane traffic enters and turns; five car
types become active over startup. All six people walk with moving limbs, first
two on marked crossings, four on sidewalks. The first crossing walker advances
at 1.5 m/s, faster than its original 1.2 m/s. Buildings and airborne reference
remain present. No traffic, frozen gait, off-road cars, floating people, wrong
routes or visibility through buildings refute the copied-scene setup. Inspect
the main view and affected camera views, and have someone confirm the
observations before using new spatial results. Pedestrians do not yield to cars; overlap remains a known
stock-fixture limitation. The ten-car default is unchanged.

After both processes exit:

```shell
python scripts/check_scenario_run.py my_city outputs/my_city_run_01 --write-json outputs/my_city_check_01.json
```

Expect every run/receiver check true: 800 complete matched frames per camera,
800 metadata/LRF, 4,000 per 125 Hz stream, clean bounded queues and shutdown.
run.json must name my_city and record seed 7, step 40, cap 5, TraCI 8874 and six
pedestrian settings. ground_truth.csv must contain **changing active** car poses
and all six changing pedestrian poses. Filter inactive slots (|x| or |y|>1000 m);
require nonzero travel and turns for active cars, not merely column existence.
For the first walker, over t=2..6 expect approximately 6 m of travel on the first
straight leg (allow one physics step/rounded CSV). This and main-view motion
establish active initialization; parsed YAML alone does not.

Safe early stop and restoration follow [world authoring](../tutorials/create-a-world.md).
Keep failed runs, use fresh output names and do not resume completed finite runs.
After stop, restore your copied config bytes, or keep your local customization.
Do not alter moving_cars or its provenance. Normal tests remain Git-independent;
strict export deliberately refuses unreviewed my_city until the named-path
[contribution review](../../CONTRIBUTING.md). No broad worlds/ export is allowed.
