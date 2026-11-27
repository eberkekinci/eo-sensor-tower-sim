# Documentation

Start with [installation](getting-started/installation.md), then
[first run and safe shutdown](getting-started/first-run.md). Run the commands from
the source directory using its `.venv`.

## Run and inspect

- [Choose an example](examples.md): single aircraft, three aircraft, or stock SUMO city.
- [Operate the tower](tutorials/operate-the-tower.md) with the [manual app](../example_apps/manual_control/README.md).
- [Install/use/reconnect the optional tracker](tutorials/example-tracker.md).
- [Check declared world assets](how-to/check-world-assets.md), including offline cache checks.
- [Record and check outputs](how-to/validate-and-record-a-run.md).
- [Command reference](reference/commands.md), [troubleshooting](troubleshooting.md).

## Connect an external client

- [Receive complete frames and telemetry](tutorials/receive-streams.md).
- [Send measurements](tutorials/measurement-control.md) (trackers never command motor rates).
- [Build your own client](tutorials/build-a-control-client.md); [example apps and extension points](../example_apps/README.md).
- [Work and restore a custom codec](how-to/custom-codecs.md).
- [Write a custom track controller](how-to/custom-controller.md) that turns measurements into tower rates.
- [Debug a tracking run against truth](how-to/debug-tracking.md): record, analyse, read the findings.

## Customize and contribute

- [Select/customize scenes](how-to/select-and-customize-scenes.md).
- [Create/edit my_example and obtain truth](tutorials/create-a-world.md).
- [Copy the supported city](how-to/copy-a-city.md).
- [Change/restore configuration](how-to/change-configuration.md), [key-by-key ownership](reference/configuration.md).
- [Contribute code/docs or a named world](../CONTRIBUTING.md).
- [Review/export source](release_manifest.md), [release validation and independent walkthrough](contributing/release-validation.md).
- [Development version and Unreleased changes](../CHANGELOG.md).

## Understand the contracts

| Subject | Read this |
|---|---|
| Source/data flow | [Architecture](concepts/architecture.md) |
| Simulation clocks, pacing and delivery | [Time and paced output](paced_output.md) |
| Image to movement | [Measurement flow](concepts/measurement-control.md) |
| Authority, expiry and STOP | [Authority and safety](concepts/authority-and-safety.md) |
| RTP pixels, metadata, EOT1/EOM2/OP1 | [Protocol reference](reference/protocols.md) |
| Devices, parent frames, signs and units | [Frames and units](reference/frames-and-units.md) |
| Shared PID/gyro/feedforward/offset APIs | [Tracking control](reference/tracking-control.md) |
| Replaceable track controller (measurements to rates) | [Track controller API](reference/track-controller.md) |
| Recording and analysing a tracking run against truth | [Tracking debug recording and analysis](reference/tracking-debug.md) |
| Replacement codec interfaces | [Codec API](reference/codec-api.md) |
| Eligible vs measured simulator builds | [Runtime compatibility](runtime.md) |
| Platforms, experimental profile and model limits | [Known limits](known_issues.md) |
| Decisions and past failure mechanisms | [Engineering lessons](reference/engineering-lessons.md) |
| Numerical checks and measured timing | [Validation](validation.md) |
| Baseline invariants | [Requirements](requirements.md) |
| External assets / source license / citation | [Provenance](asset_provenance.md), [licensing](licensing.md), [CITATION.cff](../CITATION.cff) |

Older links such as quick_start, interface_contract and world_authoring lead to
the guides listed here. Instructions for coding agents are kept separately in
agent_guides; you do not need them to install or use the simulation.
