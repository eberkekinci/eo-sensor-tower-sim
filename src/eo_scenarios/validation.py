"""Strict shared scenario validation."""
import math
from typing import Any, Mapping, Sequence
SCENARIOS_FILE="scenario configuration"

class ScenarioConfigError(ValueError):
    """A scenario cannot produce unambiguous, repeatable evidence."""

def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ScenarioConfigError(f"{SCENARIOS_FILE}: {path} must be a mapping.")
    return value

def _sequence(value: Any, path: str) -> Sequence[Any]:
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        raise ScenarioConfigError(f"{SCENARIOS_FILE}: {path} must be a list.")
    return value

def _finite(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ScenarioConfigError(f"{SCENARIOS_FILE}: {path} must be numeric.")
    result = float(value)
    if not math.isfinite(result):
        raise ScenarioConfigError(f"{SCENARIOS_FILE}: {path} must be finite.")
    return result

def _positive(value: Any, path: str) -> float:
    result = _finite(value, path)
    if result <= 0.0:
        raise ScenarioConfigError(f"{SCENARIOS_FILE}: {path} must be positive.")
    return result

def _vec3(value: Any, path: str) -> tuple[float, float, float]:
    values = _sequence(value, path)
    if len(values) != 3:
        raise ScenarioConfigError(f"{SCENARIOS_FILE}: {path} must contain exactly 3 values.")
    return tuple(_finite(item, f"{path}[{index}]") for index, item in enumerate(values))
