"""Operation-specific prerequisite checks; never starts a scene or takes its ports."""
from __future__ import annotations

import importlib
import importlib.metadata
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys

from eo_runtime import host
from eo_runtime.assets import require_world_assets


def require_free_endpoints(endpoints: list[tuple[str, int]], kind: int = socket.SOCK_DGRAM) -> None:
    probes = []
    try:
        for address, port in endpoints:
            probe = socket.socket(socket.AF_INET, kind)
            probes.append(probe)
            try:
                probe.bind((address, port))
            except OSError as error:
                raise ValueError(f"Cannot bind required {'UDP' if kind == socket.SOCK_DGRAM else 'TCP'} "
                                 f"port {address}:{port}: {error}. Preserve its owner; close only your own "
                                 "conflicting client/scene or change both endpoint configurations.") from error
    finally:
        for probe in probes:
            probe.close()


def require_native(path: Path) -> None:
    from eo_network.backends.native import _load_library
    mismatch = host.wrong_platform_library(Path(path))
    if mismatch:
        raise ValueError(f"Native bridge unavailable: {mismatch}")
    try:
        _load_library(path)
    except (RuntimeError, OSError, AttributeError) as error:
        raise ValueError(f"Native bridge unavailable or incompatible at {path}: {error}. "
                         f"{host.build_hint()}") from error


def check_build_tools() -> None:
    windows = host.is_windows()
    # CMake drives MSVC itself on Windows; make and c++ exist only on Unix.
    for name in ("cmake", "ctest") if windows else ("cmake", "ctest", "make", "c++"):
        if shutil.which(name) is None:
            raise ValueError(f"Missing native build prerequisite {name}; {host.build_tools_install_hint()}.")
    version = subprocess.run(["cmake", "--version"], check=True, capture_output=True, text=True).stdout
    match = re.search(r"version (\d+)\.(\d+)", version)
    if match is None or tuple(map(int, match.groups())) < (3, 20):
        raise ValueError("Native build requires CMake 3.20 or newer.")
    if windows:
        if host.find_msvc() is None:
            raise ValueError("No Visual Studio C++ toolset found; " + host.build_tools_install_hint() + ".")
        return
    probe = subprocess.run(["c++", "-std=c++20", "-x", "c++", "-fsyntax-only", "-"],
                           input="#include <span>\nint main() { std::span<int> s; return s.size(); }\n",
                           capture_output=True, text=True)
    if probe.returncode:
        raise ValueError(f"A working C++20 compiler/standard library is required: {probe.stderr.strip()}")


def check_controller_python() -> None:
    # Webots R2025a uses its General/pythonCommand preference (python3 default
    # on Linux, python on Windows).
    command, argv = host.webots_python_command()
    if not argv:
        raise ValueError("Webots Python command is empty; set Preferences > General > Python command "
                         "to your Python 3.12+ interpreter.")
    try:
        result = subprocess.run([*argv, "-c", "import sys; print('%d.%d' % sys.version_info[:2])"],
                                check=True, capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError(f"Webots Python command {command!r} cannot run; fix Preferences > General > Python command.") from error
    expected = f"{sys.version_info.major}.{sys.version_info.minor}"
    if result.stdout.strip() != expected:
        raise ValueError(f"Webots Python command {command!r} reports {result.stdout.strip()!r}, "
                         f"but .venv requires {expected}. Use matching Python minor versions; "
                         "recreate .venv or correct Webots Preferences > General > Python command.")


def check_run(root: Path, example: str, timing_profile: str = "baseline_25fps", *,
              controller: str | None = None, controller_settings: str | None = None) -> dict:
    """Every launch check; `controller`/`controller_settings` select a per-run track controller."""
    from eo_cli.configure import read_local
    from eo_cli.run_example import load_traffic_settings, check_sumo_runtime
    from eo_acquisition.config_loader import load_acquisition_config
    from eo_acquisition.timing_profiles import load_timing_profile
    from eo_gimbal_control.config import load_control_config
    from eo_network.config import load_network_config
    from eo_operator.config import load_operator_config, validate_pan_world
    from eo_tracking.config import load_tracking_config, with_controller
    from eo_pipeline.config import load_pipeline_config
    from eo_pipeline.emitter import load_emitter_config
    from eo_runtime.wall_pacer import load_pacer_config
    from eo_scenarios.paths import scenario_path, validate_world_bindings, declares_city_scene
    from eo_scenarios.targets import load_fleet
    from eo_scenarios.moving_cars import load_pedestrians
    if not re.fullmatch(r"[a-z][a-z0-9_]*", example):
        raise ValueError("example name must contain lowercase letters, digits, and underscores")
    world = root / "worlds" / f"{example}.wbt"
    if not world.is_file():
        raise ValueError(f"Missing example world {world}.")
    scenario = scenario_path(root, example)
    local = read_local()
    check_controller_python()
    if not (root / "protos/generated/AnimatedMavic.proto").is_file():
        raise ValueError(f"Generated Mavic asset is missing; run {host.venv_python_hint()} scripts/configure.py without --check.")
    acquisition = load_acquisition_config(root, timing_profile)
    load_control_config(root, acquisition)
    network = load_network_config(root, acquisition.cameras)
    operator = load_operator_config(root)
    tracking = with_controller(load_tracking_config(root), controller, controller_settings)
    # Build the selected track controller once so bad settings or a bad class
    # fail here, before Webots starts.
    from eo_tracking.controller import camera_models, load_track_controller
    load_track_controller(root, tracking, step_s=acquisition.basic_time_step_ms / 1000.0,
                          cameras=camera_models(acquisition),
                          motor_max_rate_rad_s=(acquisition.pan_motor.max_rate_rad_s,
                                                acquisition.tilt_motor.max_rate_rad_s))
    load_pipeline_config(root)
    period_ns = acquisition.basic_time_step_ms * 1_000_000
    profile = load_timing_profile(root, timing_profile)
    load_emitter_config(root, period_ns, latency_steps=profile.emitter_latency_steps,
                        min_spacing_ms=profile.emitter_min_spacing_ms)
    load_pacer_config(root, step_period_ns=period_ns)
    fleet = load_fleet(root, example)
    validate_world_bindings(world, example, tuple(member.def_name for member in fleet.members))
    validate_pan_world(root, operator, example)
    # Configuration owns the tower structure; the launcher writes it into the world.
    from eo_runtime.geometry import check_world_geometry, tower_proto_fields
    tower_proto_fields(root)
    check_world_geometry(world)
    assets = require_world_assets(root, [world], webots_home=Path(local["webots_home"]))
    if network.backend == "udp_rtp":
        require_native(Path(network.backend_settings["library_path"]))
    elif network.video:
        raise ValueError(f"Video requires the native udp_rtp backend. {host.build_hint()}")
    endpoints = [(operator.bind_host, operator.port)]
    if network.enabled:
        endpoints.append((network.command_channel.bind_host, network.command_channel.port))
    require_free_endpoints(endpoints)
    traffic = load_traffic_settings(scenario, world, acquisition.basic_time_step_ms) if declares_city_scene(scenario, world) else None
    pedestrians = load_pedestrians(scenario) if traffic is not None else None
    sumo = check_sumo_runtime(Path(local["webots_home"]), traffic["traci_port"]) if traffic else None
    return dict(local=local, source_world=world, scenario_config=scenario,
                traffic=traffic, pedestrians=pedestrians, sumo=sumo, assets=assets,
                track_controller={'class': tracking.controller.spec,
                                  'settings': tracking.controller.settings})


def check_tracker(root: Path, config: Path, timing_profile: str = "baseline_25fps",
                  require_display: bool = True) -> None:
    """OpenCV contrib, the bridge and free receive ports; a display unless the caller opens no window."""
    from tracker.config import load_config
    settings = load_config(config, root, timing_profile)
    hint = f'Install the optional tracker with {host.venv_python_hint()} -m pip install -e ".[tracker]"'
    try:
        cv2 = importlib.import_module("cv2")
        pin = (root / "example_apps/tracker/requirements.txt").read_text(encoding="utf-8").strip().split("==")[1]
        if importlib.metadata.version("opencv-contrib-python") != pin:
            raise ValueError(hint)
        for name in ("TrackerCSRT_create", "TrackerKCF_create"):
            if not hasattr(cv2, name):
                raise ValueError(f"OpenCV contrib tracker {name} is missing. {hint}")
    except (ImportError, OSError, importlib.metadata.PackageNotFoundError) as error:
        raise ValueError(f"OpenCV tracker dependency cannot load: {error}. {hint}") from error
    require_native(settings.library_path)
    endpoints = [(camera.host, camera.port) for camera in settings.cameras]
    endpoints += [(settings.command_host, port) for port in settings.metadata_ports]
    endpoints.append((settings.payload_imu_host, settings.payload_imu_port))
    require_free_endpoints(endpoints)
    if (require_display and host.requires_display_environment()
            and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))):
        raise ValueError("Tracker needs a desktop graphics display, including --headless-seconds; use a desktop terminal or Xvfb.")


def check_station(root: Path, config: Path, timing_profile: str = "baseline_25fps",
                  headless: bool = False) -> None:
    """The tracker's receive-side checks plus the OP1 profile the console half sends to."""
    from eo_operator.config import load_operator_config
    load_operator_config(root)
    # The station's headless run opens no window, so it needs no display.
    check_tracker(root, config, timing_profile, require_display=not headless)
    from operator_station.telemetry_receiver import load_client_decoder, load_telemetry_endpoint
    # The station decodes LRF and geometry with the simulator's codec; it must have decode().
    load_client_decoder(root)
    endpoints = [load_telemetry_endpoint(root, channel) for channel in ("lrf_range", "sensor_geometry")]
    require_free_endpoints([(item.host, item.port) for item in endpoints if item.enabled])


def check_operation(root: Path, operation: str, example: str | None = None,
                    config: Path | None = None, timing_profile: str = "baseline_25fps") -> dict:
    if operation in ("setup", "build"):
        check_build_tools()
    elif operation == "run":
        if example is None:
            raise ValueError("Specify an example: scripts/preflight.py run single_drone")
        return check_run(root, example, timing_profile)
    elif operation == "tracker":
        check_tracker(root, config or root / "example_apps/tracker/config/tracker.yaml", timing_profile)
    elif operation == "station":
        check_station(root, config or root / "example_apps/tracker/config/tracker.yaml", timing_profile)
    elif operation == "check":
        require_native(host.default_bridge_library_path(root))
    elif operation == "manual":
        from eo_operator.config import load_operator_config
        load_operator_config(root)
    else:
        raise ValueError(f"Unknown preflight operation: {operation}")
    return {}
