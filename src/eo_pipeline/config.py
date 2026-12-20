'Startup validation for `config/pipeline.yaml`.'

from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Final, Iterable, Mapping

from eo_acquisition.device_table import CAMERA_NAMES

from .queues import SUPPORTED_POLICIES

#: Relative to the project root, matching `eo_acquisition.config_loader`'s
#: convention so a controller passes one path to both loaders.
PIPELINE_FILE: Final = "config/pipeline.yaml"



#: The incoming command path is a slot, not a queue, so it is not listed here.
#: Every catalog camera needs a queue; a run keeps only the carried cameras'.
REQUIRED_STREAMS: Final = (
    *CAMERA_NAMES,
    "payload_imu", "vehicle_imu", "pan_tilt_state",
    "gimbal_state", "lrf_range", "sensor_geometry",
)


class PipelineConfigError(ValueError):
    """Raised when the pipeline configuration is missing, malformed, or inconsistent."""


@dataclass(frozen=True)
class QueueConfig:
    stream: str
    capacity: int
    policy: str


@dataclass(frozen=True)
class PipelineConfig:
    queues: Mapping[str, QueueConfig]
    command_latest_valid_only: bool
    command_count_superseded: bool
    worker_poll_timeout_s: float
    stop_on_consumer_error: bool
    shutdown_join_timeout_s: float
    diagnostics_capacity: int
    diagnostics_echo: bool

    def queue_for(self, stream: str) -> QueueConfig:
        try:
            return self.queues[stream]
        except KeyError:
            raise PipelineConfigError(
                f"no queue configured for stream {stream!r}; "
                f"configured streams: {', '.join(sorted(self.queues))}."
            ) from None


def _require(mapping: Mapping[str, Any], key: str, context: str) -> Any:
    if key not in mapping:
        raise PipelineConfigError(f"{context}: required key {key!r} is missing.")
    return mapping[key]


def _require_positive_int(mapping: Mapping[str, Any], key: str, context: str) -> int:
    value = _require(mapping, key, context)
    if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
        raise PipelineConfigError(
            f"{context}: {key!r} must be a positive integer, got {value!r}."
        )
    return value


def _require_positive_float(mapping: Mapping[str, Any], key: str, context: str) -> float:
    value = _require(mapping, key, context)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
        raise PipelineConfigError(
            f"{context}: {key!r} must be a positive number, got {value!r}."
        )
    return float(value)


def _require_bool(mapping: Mapping[str, Any], key: str, context: str) -> bool:
    value = _require(mapping, key, context)
    if not isinstance(value, bool):
        raise PipelineConfigError(f"{context}: {key!r} must be true or false, got {value!r}.")
    return value


def build_pipeline_config(document: Mapping[str, Any]) -> PipelineConfig:
    """Validate an already-parsed `pipeline.yaml` document."""
    root = _require(document, "pipeline", "pipeline.yaml")
    if not isinstance(root, Mapping):
        raise PipelineConfigError("pipeline.yaml: 'pipeline' must be a mapping.")

    raw_queues = _require(root, "queues", "pipeline")
    if not isinstance(raw_queues, Mapping):
        raise PipelineConfigError("pipeline.queues: must be a mapping of stream to settings.")

    queues: dict[str, QueueConfig] = {}
    for stream, settings in raw_queues.items():
        context = f"pipeline.queues.{stream}"
        if not isinstance(settings, Mapping):
            raise PipelineConfigError(f"{context}: must be a mapping.")
        policy = _require(settings, "policy", context)
        if policy not in SUPPORTED_POLICIES:
            raise PipelineConfigError(
                f"{context}: policy {policy!r} is not supported; "
                f"supported: {', '.join(SUPPORTED_POLICIES)}."
            )
        queues[stream] = QueueConfig(
            stream=stream,
            capacity=_require_positive_int(settings, "capacity", context),
            policy=policy,
        )

    missing = [name for name in REQUIRED_STREAMS if name not in queues]
    if missing:
        raise PipelineConfigError(
            "pipeline.queues: missing required stream(s): " + ", ".join(missing) + ". "
            "Every sensor stream path needs a bounded queue."
        )

    commands = _require(root, "commands", "pipeline")
    if not isinstance(commands, Mapping):
        raise PipelineConfigError("pipeline.commands: must be a mapping.")
    latest_only = _require_bool(commands, "latest_valid_only", "pipeline.commands")
    if not latest_only:
        raise PipelineConfigError(
            "pipeline.commands.latest_valid_only must be true. Queuing incoming commands "
            "would replay a stale backlog after a stall, contradicting the "
            "latest-valid-command-wins rule (docs/reference/requirements.md §5.6)."
        )

    workers = _require(root, "workers", "pipeline")
    if not isinstance(workers, Mapping):
        raise PipelineConfigError("pipeline.workers: must be a mapping.")

    shutdown = _require(root, "shutdown", "pipeline")
    if not isinstance(shutdown, Mapping):
        raise PipelineConfigError("pipeline.shutdown: must be a mapping.")

    diagnostics = _require(root, "diagnostics", "pipeline")
    if not isinstance(diagnostics, Mapping):
        raise PipelineConfigError("pipeline.diagnostics: must be a mapping.")

    return PipelineConfig(
        queues=queues,
        command_latest_valid_only=latest_only,
        command_count_superseded=_require_bool(commands, "count_superseded", "pipeline.commands"),
        worker_poll_timeout_s=_require_positive_float(
            workers, "poll_timeout_s", "pipeline.workers"),
        stop_on_consumer_error=_require_bool(
            workers, "stop_on_consumer_error", "pipeline.workers"),
        shutdown_join_timeout_s=_require_positive_float(
            shutdown, "join_timeout_s", "pipeline.shutdown"),
        diagnostics_capacity=_require_positive_int(
            diagnostics, "capacity", "pipeline.diagnostics"),
        diagnostics_echo=_require_bool(diagnostics, "echo", "pipeline.diagnostics"),
    )


def for_cameras(config: PipelineConfig, cameras: Iterable[str]) -> PipelineConfig:
    """`config` without the queues of catalog cameras that no tower carries."""
    carried = set(cameras)
    queues = {stream: queue for stream, queue in config.queues.items()
              if stream not in CAMERA_NAMES or stream in carried}
    return replace(config, queues=queues)


def for_towers(config: PipelineConfig, prefixes: Iterable[str],
               streams: Iterable[str]) -> PipelineConfig:
    """`config` plus a queue for each copied tower's `streams` (keyed prefix + stream),
    sized like port block 0's queue for the same stream."""
    queues = dict(config.queues)
    streams = tuple(streams)
    for prefix in prefixes:
        for stream in streams:
            queues[prefix + stream] = config.queues[stream]
    return replace(config, queues=queues)


def load_pipeline_config(project_root: Path) -> PipelineConfig:
    """Read and validate `config/pipeline.yaml` beneath `project_root`."""
    import yaml  # imported here so the package stays importable without PyYAML

    path = Path(project_root) / PIPELINE_FILE
    if not path.is_file():
        raise PipelineConfigError(f"pipeline configuration not found: {path}")
    with path.open(encoding="utf-8") as handle:
        document = yaml.safe_load(handle)
    if not isinstance(document, Mapping):
        raise PipelineConfigError(f"{path}: top level must be a mapping.")
    return build_pipeline_config(document)
