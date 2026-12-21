# Agent guide: new world

Read [project rules](project.md), [requirements](../reference/requirements.md),
[frames](../reference/frames-and-units.md), and [world authoring](../tutorials/create-a-world.md).
Use `scripts/scaffold_world.py`; keep the common tower and Supervisor. Define
deterministic targets in `config/scenarios/NAME.yaml`, preserve device names and timing,
and avoid scenario-specific copies of shared controllers. Add truth through the
common scenario loader. Validate configuration, tests, a compatible-build headless run,
cadence, real sockets, queues, safety, and clean shutdown. Before any spatial
claim, give exact GUI steps and a falsifiable prediction covering target pose,
motion, camera view, boresight, tower assembly, joint signs, and zeros, then wait
for a human reviewer's approval.
