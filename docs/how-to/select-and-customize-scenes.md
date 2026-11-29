# Choose and customize an example world

All examples share the tower, acquisition, motor safety, measurement control,
bounded workers, packet interfaces and project-owned pacing. Launch one at a
time from the source root after [installation](../getting-started/installation.md),
using its editable `.venv`:

| Example | Command | Scene |
|---|---|---|
| Single target | `python scripts/run_example.py single_drone` | One animated aircraft making a deterministic lateral pass |
| Aircraft fleet | `python scripts/run_example.py multi_drone` | Slow orbit, counter-rotating fast orbit, and repeated dive/climb |
| City traffic | `python scripts/run_example.py moving_cars` | Stock city roads/buildings, seeded SUMO cars, six walking pedestrians, stationary airborne reference |

The launcher defaults to 1,800 simulation seconds, then pauses. Add `--quit`
to close Webots automatically or `--headless --quit --duration 8` for a short
integration run. Headless mode suppresses the main view; all sensor cameras
still render. `--truth` enables the Supervisor pose CSV.

## City configuration

Install `sumo` and `sumo-tools` before launching the city. `config/scenarios/moving_cars.yaml`
owns the seed, 200 ms traffic step, ten-active-car cap, TraCI port and six
pedestrian routes/speeds/colors. Thirty fixed model slots cycle BMW X5, Tesla
Model 3, Toyota Prius, Mercedes-Benz Sprinter and Range Rover Sport SVR. Inactive
slots stay outside the scene; ten is the maximum active traffic count.

The world uses the stock `city.wbt` road layout and matching installed `city_net`
network/routes. Do not pair it with `city_traffic_net`, which belongs to another
road graph. The fixed seed and stock routes support repeatability; the release
does not implement autonomous driving. The first five car poses and all six
pedestrian poses are included in truth when requested.

Two pedestrians traverse existing marked crossings and four follow sidewalks.
Their stock walking controllers do not coordinate yielding with SUMO cars;
brief pedestrian–car overlap is an accepted limitation. Buildings and the
stationary airborne reference remain present. Higher traffic caps failed pacing
on the tested workstation; use the ten-car scene for the recorded evidence.

## Visual verification

The shipped examples have already been checked visually in Webots. Recheck the
views when you change a world, sensor placement or visible behavior; prose and
packaging edits do not change those views. For a changed world, use:

```shell
python scripts/run_example.py moving_cars --duration 60
python scripts/manual_console.py
```

The second command runs in another terminal at the same source root. In Webots inspect the
vehicle/tower and each camera overlay, then pan/tilt and center the head. Pan
positive should turn left and tilt positive should point down; zero should
look along vehicle forward and horizontally. A reversed direction or skyward
zero view indicates a frame setup problem.

For city changes, watch at least 30 simulation seconds: five recognizable car
types should enter connected lanes, turn through junctions and become occluded
by foreground objects. Six people should walk with moving limbs, two on marked
crossings and four along sidewalks. Stationary traffic after startup, cars
leaving the pavement, frozen gait, floating models or visible-through-building
targets indicate a setup problem. Have someone confirm the scene in Webots
before relying on new pose or image-level results.

Use [world authoring](../tutorials/create-a-world.md) and `templates/new_world/` for an
additional scene rather than copying shared controllers.

## Customize or add a scene

Follow [create/edit a world](../tutorials/create-a-world.md) for scripted targets,
[copy a city](copy-a-city.md) for active traffic and pedestrians, and
[change configuration](change-configuration.md) for applied settings, mirrors,
validation and safe restoration. Private authoring and reviewed distribution have
separate [contribution rules](../contributing/add-an-example.md).
