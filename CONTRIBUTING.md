# Contributing

Start with [installation](docs/getting-started/installation.md) and the
[architecture guide](docs/concepts/architecture.md). The core and example apps
share one editable installation in .venv. Install the tracker extra if you need
to work on the OpenCV app. Common dependency versions are in requirements.txt;
the optional OpenCV version is in example_apps/tracker/requirements.txt.

## Make a reviewable change

Keep each change focused and explain the problem it solves. Follow the
[requirements](docs/reference/requirements.md), especially device and frame names,
timestamps, joint physics, queue bounds, control authority and timeout behavior.
The project provides a tracker test rig; appearance-algorithm development and
automatic target selection are outside its scope. Save existing local work and
run results before making changes.

Shared code belongs in src/, Webots entry points in controllers/, external apps
in example_apps/, public commands in scripts/, maintainer utilities in tools/
and scenarios in config/scenarios/. Update the relevant guide or reference when
behavior changes, and keep older documentation links working.

Run the smallest relevant checks while working, then the affected checks from
[validation](docs/contributing/validation.md). In your review notes include the commands,
source and simulator versions, expected behavior, results and any failures.
Tests should check observable behavior or an interface boundary.

For changes to geometry, sensor orientation or visible controls, write down what
you expect to see and what would indicate a mistake before opening Webots. Have
someone check those observations in the GUI: numerical results alone cannot
show that a camera points the right way. Earlier visual checks still apply to
parts you have not changed. Keep logs, captures and failed runs in ignored output
directories so they can be reviewed later.

## Worlds, versions and source review

You can [create a local world](docs/tutorials/create-a-world.md) without Git or
changes to the export allowlist. To include a world in the distributed examples,
follow the [world contribution checklist](docs/contributing/add-an-example.md).
Passing normal tests does not add a file to the source distribution.

The package version is defined in [pyproject.toml](pyproject.toml). Record
changes that affect the software or its documentation under [Unreleased](CHANGELOG.md).
Release dates, tags and links belong in the changelog when a release is agreed.
App and wire-format identifiers describe their own compatibility and are separate
from the package version.

Review every file proposed for distribution, including files covered by an
allowlisted directory. New document paths need individual allowlist entries.
[Source packaging](docs/contributing/source-packaging.md) explains exclusions, notices and
archive creation; the [release checklist](docs/contributing/release-validation.md)
covers final validation and a walkthrough on a separate machine. Publishing
requires the maintainer's approval of the destination, visibility and operation.
