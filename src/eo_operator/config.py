"""Shared stdlib-only configuration for the console and simulator."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, fields
from pathlib import Path


@dataclass(frozen=True)
class OperatorConfig:
    codec: str
    continuous_pan: bool
    automatic_tracker_authority: bool
    bind_host: str
    port: int
    queue_capacity: int
    max_datagram_bytes: int
    receive_timeout_s: float
    heartbeat_hz: float
    command_timeout_s: float
    status_timeout_s: float
    display_refresh_hz: float
    non_tty_status_interval_s: float
    nudge_deg: float
    fast_nudge_deg: float
    max_pending_deg: float
    nudge_speed_deg_s: float
    nudge_acceleration_deg_s2: float
    nudge_gain_s_inv: float
    nudge_tolerance_deg: float
    zoom_slew_rate_deg_s: float
    wheel_speed_rad_s: float
    fast_wheel_speed_rad_s: float
    wheel_max_rad_s: float
    wheel_acceleration_rad_s2: float
    wheel_pulse_s: float
    steer_fraction: float


def load_operator_config(root: Path) -> OperatorConfig:
    path = root / "config/operator.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    expected = {field.name for field in fields(OperatorConfig)}
    if not isinstance(data, dict) or set(data) != expected:
        raise ValueError(f"{path}: keys must be exactly {sorted(expected)}")
    if data["bind_host"] != "127.0.0.1":
        raise ValueError(f"{path}: operator channel currently supports loopback only")
    for key, value in data.items():
        if key in ("continuous_pan", "automatic_tracker_authority"):
            if type(value) is not bool:
                raise ValueError(f"{path}: {key} must be boolean")
            continue
        if key in ("bind_host", "codec"):
            if not isinstance(value, str) or not value:
                raise ValueError(f"{path}: {key} must be a non-empty string")
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{path}: {key} must be finite and positive")
    for key in ("port", "queue_capacity", "max_datagram_bytes"):
        if type(data[key]) is not int:
            raise ValueError(f"{path}: {key} must be an integer")
    cfg = OperatorConfig(**data)
    if cfg.port > 65535 or cfg.queue_capacity > 256 or not 64 <= cfg.max_datagram_bytes <= 4096:
        raise ValueError(f"{path}: invalid port or queue/datagram bounds")
    if not cfg.nudge_tolerance_deg < cfg.nudge_deg <= cfg.fast_nudge_deg <= cfg.max_pending_deg:
        raise ValueError(f"{path}: require tolerance < nudge <= fast nudge <= pending travel")
    if not cfg.wheel_speed_rad_s <= cfg.fast_wheel_speed_rad_s <= cfg.wheel_max_rad_s:
        raise ValueError(f"{path}: wheel tiers exceed wheel maximum")
    if cfg.steer_fraction > 1 or cfg.wheel_pulse_s > cfg.command_timeout_s:
        raise ValueError(f"{path}: steer fraction <= 1 and pulse <= command timeout required")
    if not cfg.receive_timeout_s < 1 / cfg.heartbeat_hz < cfg.command_timeout_s < cfg.status_timeout_s:
        raise ValueError(f"{path}: require receive timeout < heartbeat period < command timeout < status timeout")
    if cfg.display_refresh_hz > cfg.heartbeat_hz:
        raise ValueError(f"{path}: display_refresh_hz cannot exceed heartbeat_hz")
    return cfg


def validate_pan_world(root: Path, config: OperatorConfig,
                       example_name: str = "multi_drone") -> None:
    """The two Webots-required fields must mirror the operator profile."""
    import re
    if not re.fullmatch(r"[a-z][a-z0-9_]*", example_name):
        raise ValueError(f"invalid example name {example_name!r}")
    world = root / "worlds" / f"{example_name}.wbt"
    text = world.read_text(encoding="utf-8")
    values = []
    for name, default in (('panMinStopRad', -3.141592), ('panMaxStopRad', 3.141592)):
        match = re.search(r'\b' + name + r'\s+([-+0-9.eE]+)', text)
        values.append(float(match.group(1)) if match else default)
    expected = [0., 0.] if config.continuous_pan else [-3.141592, 3.141592]
    if values != expected:
        raise ValueError(f'{world}: pan stops {values} disagree with config/operator.json continuous_pan={config.continuous_pan}; expected {expected}')
