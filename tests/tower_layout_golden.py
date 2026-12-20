"""Golden snapshot of the single tower's configuration-derived behaviour.

Records what the shipped configuration turns into: the frame tree and its wire
encoding, the managed EoSensorTower fields and launch-world tower nodes, the
device table, the acquisition, control, network and pipeline configurations,
the EOT1 stream tables, one encoded datagram per telemetry kind, the scripted
scenario's command sequence and the keyboard FOV steps.
tests/data/tower_layout_golden.json was recorded before the tower became a
configurable type (configurable-towers series, session 01); the default layout
must keep reproducing it.

Regenerate only on purpose, with owner approval:
    EO_REGENERATE_GOLDENS=1 .venv/bin/python tests/tower_layout_golden.py
"""
from __future__ import annotations

import dataclasses
import enum
import json
import math
import os
import shutil
import sys
import tempfile
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from eo_acquisition import device_table as dt  # noqa: E402
from eo_acquisition.config_loader import load_acquisition_config  # noqa: E402
from eo_acquisition.timing_profiles import load_timing_profiles  # noqa: E402
from eo_gimbal_control.config import load_control_config  # noqa: E402
from eo_gimbal_control.sources import KeyboardSource, ScriptedScenario  # noqa: E402
from eo_network import protocol as proto  # noqa: E402
from eo_network import wire  # noqa: E402
from eo_network.config import load_network_config  # noqa: E402
from eo_network.protocols import eot1  # noqa: E402
from eo_pipeline.config import load_pipeline_config  # noqa: E402
from eo_runtime import geometry  # noqa: E402
from eo_tracking.controller import camera_models  # noqa: E402

GOLDEN = ROOT / "tests/data/tower_layout_golden.json"
# Tracked worlds only: a git-ignored local world is absent on CI. Approved (owner,
# 2026-12-09): local_template_check was dropped from the recorded golden.
WORLDS = ("single_drone", "multi_drone", "moving_cars")
STEP_S = 0.008
SCENARIO_END_S = 70.0


def plain(value: Any) -> Any:
    """JSON-ready copy: dataclasses become dicts tagged with their type name."""
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        fields = {field.name: plain(getattr(value, field.name)) for field in dataclasses.fields(value)}
        return {"__type__": type(value).__name__, **fields}
    if isinstance(value, enum.Enum):
        return plain(value.value)
    if isinstance(value, dict):
        return {str(key): plain(item) for key, item in sorted(value.items(), key=lambda kv: str(kv[0]))}
    if isinstance(value, (frozenset, set)):
        return sorted(plain(item) for item in value)
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    if isinstance(value, Path):
        return value.relative_to(ROOT).as_posix() if value.is_absolute() and ROOT in value.parents else value.as_posix()
    if isinstance(value, float) and not math.isfinite(value):
        return {"__float__": repr(value)}
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    return {"__repr__": type(value).__name__}


def host_independent(network: dict[str, Any]) -> dict[str, Any]:
    """The network section without the bridge library's resolved path, which names
    the host's checkout and OS build. Approved (owner, 2026-12-09)."""
    network["backend_settings"].pop("library_path", None)
    return network


def encoded(payload: bytes, decoded: Any) -> dict[str, Any]:
    return {"hex": payload.hex(), "decoded": plain(decoded)}


def geometry_section() -> dict[str, Any]:
    values = geometry.load_tower_geometry(ROOT)
    payload = wire.encode_sensor_geometry(values.version, values.frames)
    return {"version": values.version, "frames": plain(values.frames),
            "payload": encoded(payload, wire.decode_sensor_geometry(payload))}


def launch_worlds() -> dict[str, dict[str, list[str]]]:
    """Each world's tower nodes (by towerName) and EoVehicleImu node after the launcher wrote them."""
    out = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name in WORLDS:
            world = Path(tmp) / f"{name}.wbt"
            shutil.copyfile(ROOT / "worlds" / f"{name}.wbt", world)
            geometry.apply_vehicle_layout(world, ROOT)
            text = world.read_text(encoding="utf-8")
            blocks = {**geometry._world_towers(text, world),
                      "EoVehicleImu": geometry._vehicle_imu_block(text, world)}
            out[name] = {node: [line.strip() for line in text[start:end].splitlines() if line.strip()]
                         for node, (start, end) in blocks.items()}
    return out


def telemetry_section(acquisition, network) -> dict[str, Any]:
    protocol = eot1.Eot1TelemetryProtocol()
    imu = proto.ImuValues((0.1, -0.2, 0.3), (0.01, 0.02, -0.03), (0.5, -0.25, 9.81))
    records = [
        proto.TelemetryRecord(proto.KIND_IMU, dt.STREAM_PAYLOAD_IMU, 7, 8_000_000, 720, imu),
        proto.TelemetryRecord(proto.KIND_IMU, dt.STREAM_VEHICLE_IMU, 7, 8_000_000, 720, imu),
        proto.TelemetryRecord(proto.KIND_ENCODER, dt.STREAM_PAN_TILT, 7, 8_000_000, 720,
                              proto.EncoderValues(0.25, -0.125)),
        proto.TelemetryRecord(proto.KIND_LRF, dt.STREAM_LRF, 7, 40_000_000, 3600,
                              proto.LrfValues(123.45, True)),
        proto.TelemetryRecord(proto.KIND_GIMBAL_STATE, "gimbal_state", 7, 8_000_000, 720,
                              proto.GimbalStateValues(
                                  0.25, -0.125, 0.5, -0.25, 0.4, None, 0.016,
                                  1.2217304763960306, 0.6981317007977318, 0.13962634015954636,
                                  "approach_max", "ok", "active", 41, 40, 2)),
    ]
    for name in dt.CAMERA_NAMES:
        camera = acquisition.cameras[name]
        video = network.video[name]
        records.append(proto.TelemetryRecord(
            proto.KIND_CAMERA_METADATA, f"{name}_metadata", 3, 40_000_000, 3600,
            proto.CameraMetadataValues(video.camera_id, name, camera.produces_grayscale,
                                       camera.width_px, camera.height_px,
                                       camera.initial_fov_rad, video.ssrc, network.payload_type)))
    values = geometry.load_tower_geometry(ROOT)
    records.append(proto.TelemetryRecord(proto.KIND_SENSOR_GEOMETRY, "sensor_geometry", 1, 0, 0, values))
    out = {}
    for record in records:
        datagrams = list(protocol.encode(record))
        assert len(datagrams) == 1
        decoded = protocol.decode(datagrams[0].payload, record.stream)
        out[f"{record.kind}:{record.stream}"] = encoded(datagrams[0].payload, decoded)
    return out


class _Keys:
    """Fake Webots keyboard that reports one key per poll call."""

    def __init__(self) -> None:
        self.pending: list[int] = []

    def getKey(self) -> int:
        return self.pending.pop(0) if self.pending else -1


def keyboard_fov(acquisition) -> list[Any]:
    keyboard = _Keys()
    source = KeyboardSource(keyboard, acquisition, 0.5, 0.5)
    commands = []
    for step, key in enumerate("1121221"):
        keyboard.pending.append(ord(key))
        commands += source.poll(step * STEP_S)
    return plain(commands)


def scripted_scenario(acquisition) -> list[Any]:
    """Every command, with runs of equal movement commands on consecutive steps
    and sequence numbers collapsed into one entry with a count."""
    scenario = ScriptedScenario(acquisition)
    entries: list[dict[str, Any]] = []
    run: dict[str, Any] | None = None
    for step in range(round(SCENARIO_END_S / STEP_S)):
        for command in scenario.poll(step * STEP_S):
            item = plain(command)
            if item["__type__"] == "MovementCommand":
                rates = [item["pan_rate_rad_s"], item["tilt_rate_rad_s"]]
                if (run is not None and run["rates"] == rates
                        and step == run["step"] + run["count"]
                        and item["seq"] == run["seq"] + run["count"]):
                    run["count"] += 1
                    continue
                run = {"step": step, "seq": item["seq"], "rates": rates, "count": 1,
                       "first": item}
                entries.append({"movement_run": run})
            else:
                run = None
                entries.append({"step": step, "command": item})
    return entries


def snapshot() -> dict[str, Any]:
    default_profile, profiles = load_timing_profiles(ROOT)
    acquisition = load_acquisition_config(ROOT)
    network = load_network_config(ROOT, acquisition.cameras)
    return {
        "geometry": geometry_section(),
        "tower_proto_fields": {"towers": plain(geometry.tower_proto_fields(ROOT)),
                               "vehicle_imu": plain(geometry.vehicle_imu_proto_fields(ROOT))},
        "managed_proto_fields": {"EoSensorTower": list(geometry.MANAGED_PROTO_FIELDS),
                                 "EoVehicleImu": list(geometry.VEHICLE_IMU_FIELD_KINDS)},
        "launch_worlds": launch_worlds(),
        "device_table": {
            "devices": plain(dt.DEVICES),
            "camera_names": list(dt.CAMERA_NAMES),
            "native_streams": list(dt.NATIVE_STREAMS),
        },
        "acquisition": {"default_profile": default_profile,
                        **{name: plain(load_acquisition_config(ROOT, name)) for name in sorted(profiles)}},
        "control": plain(load_control_config(ROOT, acquisition)),
        "network": host_independent(plain(network)),
        "pipeline": plain(load_pipeline_config(ROOT)),
        "eot1": {
            "camera_streams": list(eot1._CAMERA_STREAMS),
            "imu_message_types": plain(eot1._IMU_MESSAGE_TYPES),
        },
        "camera_models": plain(camera_models(acquisition)),
        "telemetry": telemetry_section(acquisition, network),
        "scripted_scenario": scripted_scenario(acquisition),
        "keyboard_fov": keyboard_fov(acquisition),
    }


def main() -> int:
    if os.environ.get("EO_REGENERATE_GOLDENS") != "1":
        print("Refusing to overwrite the goldens; set EO_REGENERATE_GOLDENS=1 to regenerate.")
        return 2
    GOLDEN.parent.mkdir(parents=True, exist_ok=True)
    GOLDEN.write_text(json.dumps(snapshot(), allow_nan=False, indent=1, sort_keys=True) + "\n",
                      encoding="utf-8")
    print(f"wrote {GOLDEN}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
