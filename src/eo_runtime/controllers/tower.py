'EO full sensor streaming with independent manual/tracker authority.'
from __future__ import annotations
import os
import sys
from dataclasses import replace
from pathlib import Path


from eo_runtime.paths import project_root
ROOT = project_root()
import yaml
if "EO_SCENE_RESULTS_DIR" in os.environ:
    sys.argv[:] = [arg for arg in sys.argv if not arg.startswith("--results-dir=")]
    sys.argv.append("--results-dir=" + os.environ["EO_SCENE_RESULTS_DIR"] + "/operator")
if not any(arg.startswith("--results-dir=") for arg in sys.argv[1:]):
    sys.argv.append("--results-dir=outputs/current/operator")
from eo_runtime.controllers.network import SensorNetworkController, RESULTS_DIR
from eo_runtime.controllers.tower_runtime import TowerRuntime
from eo_operator.config import load_operator_config, validate_pan_world
from eo_operator.protocol import load_operator_codec

from eo_tracking.config import controller_from_environment, load_tracking_config
from eo_tracking.measurement import load_measurement_codec
from eo_runtime.build_policy import installed_commit
from eo_debug.tower import tracking_debug_enabled


class TowerController(SensorNetworkController):
    def __init__(self) -> None:
        examples = [arg.split("=", 1)[1] for arg in sys.argv[1:]
                    if arg.startswith("--example=")]
        if len(examples) > 1:
            raise ValueError("Specify --example only once")
        self.example_name = examples[0] if examples else "multi_drone"
        # run_example.py --track-controller selects another controller for this run.
        self.tracking_config = controller_from_environment(load_tracking_config(ROOT))
        cfg = load_operator_config(ROOT)
        self.operator_codec = load_operator_codec(cfg.codec)
        # Trackers send EOM2 measurements (and EOT1 FOV requests) only; they
        # never command motor rates. Each tower closes its track loop itself.
        self.measurement_codec = load_measurement_codec(self.tracking_config.measurement_codec)
        validate_pan_world(ROOT, cfg, self.example_name)
        if "EO_MANUAL_PORT" in os.environ:
            port = int(os.environ["EO_MANUAL_PORT"])
            if not 1 <= port <= 65535:
                raise ValueError("EO_MANUAL_PORT must be in 1..65535")
            cfg = replace(cfg, port=port)
        if "EO_MANUAL_DURATION_S" in os.environ:
            os.environ["EO_NETWORK_DURATION_S"] = os.environ["EO_MANUAL_DURATION_S"]
        self.operator_config = cfg
        #: Port block 0's OP1 port; tower k adds k * network.port_block_step.
        self.operator_base_port = cfg.port
        super().__init__()
        try:
            if tracking_debug_enabled():
                self._start_tracking_debug()
        except Exception:
            super()._shutdown()
            raise
        tower = self.towers[0]
        authority = ("automatic acquisition authority" if cfg.automatic_tracker_authority
                     else "explicit M/T authority")
        print(f"[operator] OP1 manual on {cfg.bind_host}:{tower.ports.operator_port}; "
              f"measurement tracker on {tower.ports.command_port}; startup MANUAL; "
              f"{authority}; track controller {tower.operator.controller_name}", flush=True)
        for tower in self.towers[1:]:
            print(f"[operator] {tower.spec.name}: OP1 manual on {cfg.bind_host}:"
                  f"{tower.ports.operator_port}; measurement tracker on {tower.ports.command_port}; "
                  f"cameras {', '.join(tower.acquisition.cameras)}; port block {tower.spec.port_block}",
                  flush=True)

    def _make_tower(self, spec, registry, ports, wheels) -> TowerRuntime:
        return TowerRuntime(
            spec=spec, acquisition=self.tower_acquisitions[spec.name],
            control=self.tower_controls[spec.name], registry=registry, ports=ports,
            network=self.network, backend=self.backend, diagnostics=self.diagnostics,
            operator_config=self.operator_config, operator_codec=self.operator_codec,
            tracking_config=self.tracking_config, measurement_codec=self.measurement_codec,
            command_protocol=self.command_protocol, step_s=self.time_step_ms / 1000.0,
            wheels=wheels)

    def _status_identity(self) -> dict:
        simulation = yaml.safe_load((ROOT / "config/simulation.yaml").read_text(encoding="utf-8"))[
            "simulation"]
        home = os.environ.get("WEBOTS_HOME")
        actual_commit = installed_commit(Path(home)) if home else "unknown"
        camera_rates = {round(1000 / camera.sampling_period_ms, 6) for camera in self.cameras.values()}
        rate = next(iter(camera_rates)) if len(camera_rates) == 1 else "mixed"
        rate_text = f"{rate:g}" if isinstance(rate, float) else rate
        return {
            "world": f"worlds/{self.example_name}.wbt",
            "build": f"{simulation['simulator']} {actual_commit[:12]}",
            "profile": f"{self.timing_profile.name}: {self.time_step_ms} ms / {rate_text} fps",
            "run": str(RESULTS_DIR),
        }

    def _start_tracking_debug(self) -> None:
        """--debug-tracking: a recorder per tower, in its results directory; off runs never reach this."""
        from eo_debug import load_logging_bounds
        from eo_debug.tower import DIRECTORY, TrackingDebugRecorder, tower_identity
        capacity, timeout = load_logging_bounds(ROOT)
        for tower in self.towers:
            results = tower.results_dir(RESULTS_DIR)
            identity = tower_identity(operator=tower.operator, geometry=self.geometry,
                                      timing_profile=self.timing_profile.name,
                                      step_s=self.time_step_ms / 1000.0,
                                      example=self.example_name, results_dir=results,
                                      tower=tower.spec.name, frame_prefix=tower.spec.frame_prefix)
            tower.tracking_debug = TrackingDebugRecorder(
                results / DIRECTORY, operator=tower.operator, fov_registry=self.outputs.fov,
                identity=identity, capacity=capacity, join_timeout_s=timeout)
            # Each camera's frame metadata goes to the tower that carries it.
            for name in tower.acquisition.cameras:
                self.outputs.video_senders[name].trace = tower.tracking_debug.frame_metadata
            print(f"[operator] tracking debug recording{tower.label}: {results / DIRECTORY}", flush=True)


if __name__ == "__main__":
    TowerController().run()
