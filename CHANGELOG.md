# Changelog

## Unreleased

Changes are collected here while the project is in development. The package
version is in [pyproject.toml](pyproject.toml). Use a commit or source archive
SHA-256 to identify the exact snapshot you ran.

- Preserved engineering lessons from the original workspace and restored declared
  world-asset checks before simulator launch, with offline-cache diagnostics.
- Reorganized shared eo_* packages under src/, kept stable Webots/public command
  entry points, and grouped scenario configuration under config/scenarios/.
- Packaged the existing manual console and optional OpenCV tracker as external
  example apps in one editable installation, with OpenCV remaining optional.
- Added operation-selected preflight and Git-independent clone/archive setup,
  normal validation and local authoring. Reviewed-source export remains separate
  and retains three individually named built-in worlds.
- Added complete-frame/metadata receiving, measurement/rate safety demonstrations,
  timestamp-preserving codec substitution/restoration, deterministic world
  authoring and configuration-ownership guides.
- Added task-based navigation, command and output guides, contribution and source
  review checklists, and a walkthrough checklist for a separate machine.
- Edited the guides and project notices for clearer, more natural language.

The default remains 8 ms / 25 fps. The 50 fps profile remains EXPERIMENTAL after
its failed long pacing gate. Tracker algorithms, physical/control/safety behavior
and existing device/frame contracts are unchanged by this repository/doc work.
Ground-truth tracking-error reporting is still deferred. See
[known limits](docs/known_issues.md) and the
[release checklist](docs/contributing/release-validation.md) for outstanding validation.
