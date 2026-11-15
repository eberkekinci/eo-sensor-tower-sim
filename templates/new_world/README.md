# New world template

From the installed source root:

```bash
.venv/bin/python scripts/scaffold_world.py my_example
.venv/bin/python scripts/preflight.py run my_example
```

Next, follow [create and edit a world](../../docs/tutorials/create-a-world.md).
It explains what to expect in Webots, how to check the output, and how to stop
and restore your changes. The scaffold
refuses overwrites, writes config/scenarios/my_example.yaml and shares the common
tower/scene controllers. --with-controller adds only a target-local visual/device
hook; the Supervisor controls the target pose. Reuse the shared controllers.

Normal validation accepts local worlds without Git. Distribution needs the
[contribution review](../../CONTRIBUTING.md) of its paths, provenance and tests;
creating a world does not automatically include it in an export. [Configuration mirrors](../../docs/reference/configuration.md)
explain which YAML fields need world/PROTO edits.
