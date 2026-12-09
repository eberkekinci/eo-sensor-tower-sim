"""Scenario configuration selection shared by launchers and controllers."""
from pathlib import Path
import re

def scenario_path(root: Path, name: str) -> Path:
    """Prefer the grouped home only when there is no legacy copy; never guess."""
    if re.fullmatch(r"[a-z][a-z0-9_]*", name) is None:
        raise ValueError(f"Invalid scenario name {name!r}.")
    root = Path(root).resolve()
    current = root / "config/scenarios" / f"{name}.yaml"
    legacy = root / "config" / f"{name}.yaml"
    if current.exists() and legacy.exists():
        raise ValueError(f"Ambiguous scenario {name!r}: both {current} and {legacy} exist. "
                         "Keep one configuration; no implicit precedence is applied.")
    if current.is_file():
        return current
    if legacy.is_file():
        return legacy
    raise ValueError(f"Missing scenario {name!r}: expected {current} (legacy fallback: {legacy}).")


def validate_world_bindings(world: Path, name: str, member_defs: tuple[str, ...]) -> None:
    """Check the supported common-controller world contract before launch.

    This is a declaration check, not a general VRML parser or a substitute for
    loading Webots. Comments cannot satisfy the required declarations.
    """
    reserved = {"PIONEER_3AT", "EO_SENSOR_TOWER", "EO_VEHICLE_IMU", "SUPERVISOR"}
    # EO_SENSOR_TOWER_<NAME>: the launcher adds a node per copied tower (eo_runtime.geometry.tower_def).
    if reserved.intersection(member_defs) or any(d.startswith("EO_SENSOR_TOWER_") for d in member_defs):
        raise ValueError(f"{world}: target DEFs cannot reuse reserved rig/Supervisor DEFs "
                         f"(including EO_SENSOR_TOWER_<NAME>).")
    text = re.sub(r"(?m)#.*$", "", world.read_text(encoding="utf-8"))
    for argument, expected in (("example", name), ("scenario", name)):
        values = re.findall(r'"--' + argument + r'=([^"\s]+)"', text)
        if values != [expected]:
            raise ValueError(f"{world}: require exactly one --{argument}={expected} "
                             f"controller argument; found {values}. Update both copied-scene names.")
    for controller in ("eo_tower_controller", "eo_scene_supervisor"):
        if len(re.findall(r'\bcontroller\s+"' + controller + r'"', text)) != 1:
            raise ValueError(f"{world}: require exactly one common {controller} controller.")
    for node in ("PIONEER_3AT", "EO_SENSOR_TOWER", "EO_VEHICLE_IMU", "SUPERVISOR", *member_defs):
        if len(re.findall(r"\bDEF\s+" + re.escape(node) + r"\s+", text)) != 1:
            raise ValueError(f"{world}: require exactly one DEF {node}.")


def declares_city_scene(scenario: Path, world: Path) -> bool:
    """Select stock city initialization from declarations, independent of name.

    The supported city fixture is one SumoInterface plus the six-pedestrian
    generated block. Partial copies must fail instead of silently ignoring YAML.
    """
    import yaml
    from .moving_cars import BEGIN, END
    document = yaml.safe_load(scenario.read_text(encoding="utf-8"))
    source = world.read_text(encoding="utf-8")
    text = re.sub(r"(?m)#.*$", "", source)
    interfaces = len(re.findall(r"(?m)^SumoInterface\s*\{", text))
    declarations = ("traffic" in document, "pedestrians" in document,
                    interfaces != 0, BEGIN in source or END in source)
    if not any(declarations):
        return False
    if not all(declarations) or interfaces != 1:
        raise ValueError(f"{scenario} / {world}: a supported city copy needs traffic, "
                         "pedestrians, one SumoInterface and one generated pedestrian block together.")
    if source.count(BEGIN) != 1 or source.count(END) != 1 or source.index(BEGIN) >= source.index(END):
        raise ValueError(f"{world}: require one ordered generated pedestrian block.")
    if not re.search(r'\bnetworkFiles\s+"WEBOTS_HOME/projects/vehicles/worlds/city_net"', text):
        raise ValueError(f"{world}: supported city copies require the stock city_net network.")
    return True
