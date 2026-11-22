"""config/tracking_analysis.json: the analyser's engineering tolerances (strict).

Every threshold is a pair {"warning", "problem"}: the size of an effect that
matters, in the unit its name gives. Most grow worse upwards; the loop's phase
margin grows worse downwards. Whether an effect is real comes from statistics
(confidence intervals), not from these numbers.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Mapping

PAIR, NUMBER, COUNT, RANGE = "pair", "number", "count", "range"

SCHEMA: dict[str, Any] = {
    "schema_version": COUNT,
    "statistics": {"confidence_level": NUMBER, "bootstrap_resamples": COUNT, "min_samples": COUNT},
    "association": {"gate_sigma": NUMBER, "gate_margin_px": NUMBER, "switch_cost": NUMBER,
                    "min_switch_frames": COUNT, "nothing_near_fraction": PAIR},
    "tracker": {name: PAIR for name in (
        "fov_error_deg", "axis_scale_mismatch", "bias_px", "noise_px", "latency_p95_s",
        "lag_frames", "ff_scale_error", "ff_lag_s", "ff_camera_rotation", "refused_fraction")},
    "controller": {"wrong_direction_slope_per_s": PAIR, "call_p99_step_fraction": PAIR,
                   "resets_per_minute": PAIR, "compensation_error_px": PAIR,
                   "saturation_fraction": PAIR, "deadband_cycle_ratio_range": RANGE},
    "motors": {"tau_s": PAIR, "delay_s": PAIR, "gain_shortfall": PAIR, "saturation_fraction": PAIR,
               "fit_max_delay_s": NUMBER, "fit_max_tau_s": NUMBER, "fit_tau_step_s": NUMBER,
               "fit_min_r2": NUMBER},
    "outcome": {"oscillation_amplitude_px": PAIR, "sustained_decay_ratio": NUMBER,
                "oscillation_min_hz": NUMBER, "steady_offset_px": PAIR, "settle_band_px": NUMBER,
                "settle_hold_s": NUMBER, "settling_s": PAIR, "min_segment_s": NUMBER},
    "loop": {"phase_margin_deg": PAIR, "frequencies": COUNT},
    "simulator": {"gyro_scale_error": PAIR, "gyro_bias_rad_s": PAIR, "encoder_error_mrad": PAIR},
}
SCHEMA_VERSION = 1
#: Thresholds where smaller is worse.
class AnalysisConfigError(ValueError):
    """config/tracking_analysis.json is missing or invalid."""


LOWER_IS_WORSE = {("loop", "phase_margin_deg")}


def _number(value: Any, label: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise AnalysisConfigError(f"{label} must be a finite number")
    return float(value)


def _validate(schema: Mapping[str, Any], data: Any, path: str) -> dict[str, Any]:
    if not isinstance(data, dict) or set(data) != set(schema):
        missing = set(schema) - set(data) if isinstance(data, dict) else set(schema)
        unknown = set(data) - set(schema) if isinstance(data, dict) else set()
        raise AnalysisConfigError(f"{path}: missing {sorted(missing)}, unknown {sorted(unknown)}")
    result: dict[str, Any] = {}
    for key, kind in schema.items():
        label, value = f"{path}.{key}", data[key]
        if isinstance(kind, dict):
            result[key] = _validate(kind, value, label)
        elif kind == PAIR:
            if not isinstance(value, dict) or set(value) != {"warning", "problem"}:
                raise AnalysisConfigError(f"{label} needs exactly warning and problem")
            pair = {k: _number(value[k], f"{label}.{k}") for k in ("warning", "problem")}
            lower = (path.split(".")[-1], key) in LOWER_IS_WORSE
            if (pair["problem"] > pair["warning"]) if lower else (pair["problem"] < pair["warning"]):
                raise AnalysisConfigError(f"{label}: problem must be at least as severe as warning")
            result[key] = pair
        elif kind == RANGE:
            if (not isinstance(value, list) or len(value) != 2
                    or not _number(value[0], label) < _number(value[1], label)):
                raise AnalysisConfigError(f"{label} must be [low, high] with low < high")
            result[key] = [float(value[0]), float(value[1])]
        elif kind == COUNT:
            if type(value) is not int or value < 1:
                raise AnalysisConfigError(f"{label} must be a positive integer")
            result[key] = value
        else:
            result[key] = _number(value, label)
            if result[key] < 0:
                raise AnalysisConfigError(f"{label} must not be negative")
    return result


def load_analysis_config(path: Path) -> tuple[dict[str, Any], str]:
    """(validated configuration, sha256 of the file)."""
    try:
        raw = Path(path).read_bytes()
    except OSError as error:
        raise AnalysisConfigError(f"{path}: cannot read: {error}") from error
    try:
        data = json.loads(raw.decode("utf-8"))
    except ValueError as error:
        raise AnalysisConfigError(f"{path}: invalid JSON: {error}") from error
    config = _validate(SCHEMA, data, str(path))
    if config["schema_version"] != SCHEMA_VERSION:
        raise AnalysisConfigError(f"{path}: schema_version must be {SCHEMA_VERSION}")
    if not 0.5 < config["statistics"]["confidence_level"] < 1:
        raise AnalysisConfigError(f"{path}: statistics.confidence_level must be between 0.5 and 1")
    return config, hashlib.sha256(raw).hexdigest()
