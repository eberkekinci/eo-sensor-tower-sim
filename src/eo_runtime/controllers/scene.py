'EO airborne-target Supervisor: fly a configured fleet, paced to real time.'

from __future__ import annotations

import csv
import itertools
import math
import os
import sys
from pathlib import Path
from typing import Final

from controller import Supervisor

from eo_runtime.host import enable_high_resolution_timer, monotonic_ns as host_monotonic_ns
from eo_runtime.paths import project_root
PROJECT_ROOT: Final = project_root()

from eo_scenarios.propeller_animation import PropellerAnimation, load_propeller_animation
from eo_scenarios.targets import (  # noqa: E402
    Fleet,
    load_fleet,
    scenario_name_from_argv,
)
from eo_scenarios.validation import ScenarioConfigError  # noqa: E402
from eo_acquisition.timing_profiles import (  # noqa: E402
    TimingProfileError,
    load_timing_profile,
    timing_profile_name_from_argv,
)
from eo_runtime.world_settings import world_run_settings  # noqa: E402
from eo_debug.ground_truth import sensor_head_label, truth_values  # noqa: E402
from eo_runtime.wall_pacer import (  # noqa: E402
    NS_PER_MS,
    AbsoluteDeadlinePacer,
    PacerConfigError,
    RunInvalidated,
    load_pacer_config,
)

RESULTS_DIR: Final = PROJECT_ROOT / os.environ.get("EO_SCENE_RESULTS_DIR", "outputs/current")


class SceneSupervisor(Supervisor):
    def __init__(self) -> None:
        super().__init__()
        try:
            selected_profile = timing_profile_name_from_argv(sys.argv[1:])
            self.timing_profile = load_timing_profile(PROJECT_ROOT, selected_profile)
        except TimingProfileError as error:
            raise RuntimeError(f"EO timing profile is invalid: {error}") from error
        try:
            self.scenario_name = scenario_name_from_argv(sys.argv[1:])
        except ScenarioConfigError as error:
            raise RuntimeError(f"EO scenario selection is invalid: {error}") from error
        self.time_step_ms = int(self.getBasicTimeStep())
        if self.time_step_ms != self.timing_profile.basic_time_step_ms:
            raise RuntimeError(
                f"EO timing profile {self.timing_profile.name!r} expects a "
                f"{self.timing_profile.basic_time_step_ms} ms step; the world declares "
                f"{self.time_step_ms} ms. Launch through scripts/run_example.py.")
        try:
            self.fleet: Fleet = load_fleet(PROJECT_ROOT, self.scenario_name)
        except ScenarioConfigError as error:
            raise RuntimeError(f"EO fleet configuration is invalid: {error}") from error

        self.duration_s = self.fleet.duration_s
        raw_duration = os.environ.get("EO_SCENE_DURATION_S")
        if raw_duration is None:
            # Fall back to the world's own customData, parsed by the same code
            # used by the public launcher.
            world_duration, self.continue_after_pacing_invalidation = (
                world_run_settings(self.getCustomData()))
            raw_duration = world_duration or None
        else:
            self.continue_after_pacing_invalidation = os.environ.get("EO_VALIDATION_RUN", "0") != "1"
        if raw_duration:
            try:
                self.duration_s = float(raw_duration)
            except ValueError as error:
                raise RuntimeError("EO duration must be numeric.") from error
        if not math.isfinite(self.duration_s) or self.duration_s <= 0.0:
            raise RuntimeError("EO duration must be finite and positive.")

        # Resolve every DEF up front. A fleet entry naming a node this world does
        # not contain would otherwise be a silent no-op: the aircraft simply
        # would not move.
        self.nodes = []
        for member in self.fleet.members:
            node = self.getFromDef(member.def_name)
            if node is None:
                raise RuntimeError(
                    f"Fleet member {member.member_id!r} names DEF {member.def_name}, which is "
                    f"absent from this world. Add the node or remove the entry from "
                    f"config/scenarios/{self.scenario_name}.yaml (or its explicit legacy fallback).")
            translation, rotation = node.getField("translation"), node.getField("rotation")
            if translation is None or rotation is None:
                raise RuntimeError(
                    f"DEF {member.def_name} must expose translation and rotation fields.")
            self.nodes.append((member, node, translation, rotation))

        self.propeller_animation = (
            PropellerAnimation(load_propeller_animation(PROJECT_ROOT),
                [(member.member_id, node) for member, node, *_ in self.nodes])
            if self.fleet.target_type == "aircraft" else None
        )

        # Ground truth covers "drone, vehicle, and sensor-head poses"
        # whenever those nodes exist in the example world.
        self.vehicle = self.getFromDef("PIONEER_3AT")
        # Every tower's node (the launcher adds the copies) and its sensor head, as
        # (truth label, node): "sensor_head" for the first tower, "<tower>_sensor_head" after.
        self.sensor_heads: list[tuple[str, object]] = []
        towers = self._tower_nodes()
        for index, (name, tower) in enumerate(towers.items()):
            label = sensor_head_label(name, index == 0)
            self.sensor_heads.append((label, tower.getFromProtoDef("SENSOR_HEAD")))
        if towers:
            self._verify_tower_geometry(towers)
        # Every SUMO pool slot a car can occupy. Webots' SUMO interface registers
        # only the first maxVehicles SUMO_VEHICLE<i> slots (sumo_supervisor
        # get_initial_vehicles) and never creates more once that limit is reached,
        # so higher slots never move: they stay parked at x = 10000 m. A slot the
        # interface frees is parked there too until reused. Reading the others
        # would cost a Supervisor message per slot and step for nothing (moving_cars
        # has no per-step headroom). Other examples have no such DEFs and retain
        # their truth layout.
        limit = self._sumo_vehicle_limit()
        self.traffic_nodes = []
        for index in itertools.count():
            node = self.getFromDef(f"SUMO_VEHICLE{index}")
            if node is None or (limit is not None and index >= limit):
                break
            self.traffic_nodes.append((index, node))
        self.pedestrian_nodes = []
        for index in itertools.count():
            node = self.getFromDef(f"EO_PEDESTRIAN{index}")
            if node is None:
                break
            self.pedestrian_nodes.append((index, node))

        self.paced = os.environ.get("EO_SCENE_PACED", "1").strip() != "0"
        self.pacer: AbsoluteDeadlinePacer | None = None
        if self.paced:
            try:
                config = load_pacer_config(
                    PROJECT_ROOT,
                    step_period_ns=self.timing_profile.realtime_pacing_step_period_ns,
                )
            except PacerConfigError as error:
                raise RuntimeError(f"EO pacing configuration is invalid: {error}") from error
            if config.step_period_ns != self.time_step_ms * NS_PER_MS:
                raise RuntimeError(
                    "Configured pacing step period does not match the selected world step.")
            self.pacer = AbsoluteDeadlinePacer(config)
        self.pacing_active = self.pacer is not None

        self.truth_writer = None
        self.truth_file = None
        # Debug only (run_example.py --truth-stream): truth rows also go to the
        # oracle tracker over the network, from a worker thread.
        self.truth_stream = None
        self.truth_stream_sender = None
        stream = os.environ.get("EO_SCENE_TRUTH_STREAM", "0").strip() == "1"
        if os.environ.get("EO_SCENE_TRUTH", "0").strip() == "1":
            self._open_truth_log(stream)
        elif stream:
            raise RuntimeError("EO_SCENE_TRUTH_STREAM needs truth (EO_SCENE_TRUTH=1); "
                               "launch through run_example.py --truth-stream.")


    def _sumo_vehicle_limit(self) -> int | None:
        """The world's SumoInterface maxVehicles (the launcher writes it from the
        scenario's traffic.max_vehicles), or None without a SumoInterface."""
        children = self.getRoot().getField("children")
        for i in range(children.getCount()):
            node = children.getMFNode(i)
            if node is not None and node.getTypeName() == "SumoInterface":
                return int(node.getField("maxVehicles").getSFInt32())
        return None

    def _tower_nodes(self) -> dict:
        """Each layout tower's node by tower name, in layout order; none in a world without towers."""
        from eo_acquisition.config_loader import load_layout
        from eo_runtime.geometry import tower_def

        first = self.getFromDef("EO_SENSOR_TOWER")
        if first is None:
            return {}
        towers = load_layout(PROJECT_ROOT).towers
        nodes = {}
        for index, spec in enumerate(towers):
            node = first if index == 0 else self.getFromDef(tower_def(index, spec.name))
            if node is None and spec.mount.rides and spec.mount.parent_tower in nodes:
                # A riding tower's node sits in its parent's headSlot.
                slot = nodes[spec.mount.parent_tower].getField("headSlot")
                node = next((child for child in (slot.getMFNode(i) for i in range(slot.getCount()))
                             if child.getTypeName() == "EoSensorTower"), None) if slot is not None else None
            if node is None:
                raise RuntimeError(
                    f"tower {spec.name!r} of config/towers.yaml has no DEF {tower_def(index, spec.name)} "
                    f"node in this world. Launch through scripts/run_example.py, which adds it.")
            nodes[spec.name] = node
        return nodes

    def _verify_tower_geometry(self, towers: dict) -> None:
        """The scene must be the structure the simulator publishes (config owns it).

        The launcher writes the configured geometry into the world it runs; a
        world opened directly uses the PROTO defaults, which can differ once the
        configuration changes. Refuse to run rather than publish a wrong tree.
        """
        from eo_runtime.geometry import geometry_mismatches

        def reader(node, proto: str):
            def read(name: str, kind: str):
                field = node.getField(name)
                if field is None:
                    raise RuntimeError(f"{proto} has no {name} field.")
                if kind == "MFVec3f":
                    return [field.getMFVec3f(index) for index in range(field.getCount())]
                return getattr(field, f"get{kind}")()
            return read

        imu = self.getFromDef("EO_VEHICLE_IMU")
        scene = {node.getField("towerName").getSFString(): reader(node, "EoSensorTower")
                 for node in towers.values()}
        problems = geometry_mismatches(PROJECT_ROOT, scene,
                                       reader(imu, "EoVehicleImu") if imu is not None else None)
        if problems:
            raise RuntimeError(
                "EO tower geometry in this world differs from config/towers.yaml and "
                "config/sensors.yaml, so the published sensor_geometry would be wrong: "
                + "; ".join(problems) + ". Launch through scripts/run_example.py, which "
                "writes the configured geometry into the world.")
    def _open_truth_log(self, stream: bool = False) -> None:
        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        from eo_debug import RecordLog, load_logging_bounds
        from eo_debug.ground_truth import truth_layout
        self.truth_pose_nodes = [(label, node) for label, node in
                                 (("vehicle", self.vehicle), *self.sensor_heads)
                                 if node is not None]
        fields, formats = truth_layout(
            [label for label, _ in self.truth_pose_nodes],
            [member.member_id for member in self.fleet.members],
            [index for index, _ in self.traffic_nodes],
            [index for index, _ in self.pedestrian_nodes],
            readback_ids=[member.member_id for member in self.fleet.members])
        capacity, timeout = load_logging_bounds(PROJECT_ROOT)
        self.truth_file = RecordLog(RESULTS_DIR / "ground_truth.csv", fields, formats,
                                    capacity=capacity, join_timeout_s=timeout)
        self.truth_writer = self.truth_file.append
        # City cars and pedestrians: Webots sends tracked poses with every step,
        # so reading them costs no request round trip on the simulation thread
        # (getPosition and getOrientation cost one each). Their tracked poses equal
        # the two requests bit for bit. The vehicle and sensor head keep the direct
        # requests: the tracked pose of the sensor head, at the end of the pan/tilt
        # joint chain, does not follow the physics (it stays at its initial pose).
        # Fleet members get a tracked readback next to their commanded pose: it
        # ties the readback timing (cars, pedestrians) to the commanded pose's,
        # which camera images measure (tools/validation/check_truth_alignment.py).
        for _, node in (*self.traffic_nodes, *self.pedestrian_nodes):
            node.enablePoseTracking(self.time_step_ms)
        # Planar truth (x, y, z, yaw) needs 5 of the tracked pose's 16 values. The
        # Python Node.getPose builds a 16-element list per call (about 13 us); with
        # every SUMO slot recorded that was 0.4 ms per step, enough to stop
        # moving_cars catching up after its camera render steps. Read the 5 values
        # straight from the pose the controller library already holds (no request).
        from controller.wb import wb
        self._get_pose = wb.wb_supervisor_node_get_pose
        self._planar_refs = [node._ref for _, node in (*self.traffic_nodes, *self.pedestrian_nodes)]
        for _, node, *_ in self.nodes:
            node.enablePoseTracking(self.time_step_ms)
        records = self._write_truth_targets()
        if stream:
            from eo_debug.truth_stream import RowLayout, open_truth_stream
            layout = RowLayout([label for label, _ in self.truth_pose_nodes], len(self.nodes),
                               len(self.nodes), len(self._planar_refs), self.time_step_ms / 1000.0)
            self.truth_stream_sender = open_truth_stream(PROJECT_ROOT, layout, records,
                                                         self.timing_profile.name)
            self.truth_stream = self.truth_stream_sender.offer
            ports = ", ".join(f"{address[0]}:{address[1]}" + ("" if head == "sensor_head" else f" ({head})")
                              for head, address in self.truth_stream_sender.heads)
            print(f"[scene] debug truth stream to {ports} ({len(records)} targets)", flush=True)

    def _write_truth_targets(self) -> list:
        """truth_targets.json: each truth target's collision-shape box (startup only)."""
        from eo_debug import target_extent as te
        entries = [(member.member_id, "fleet", te.POSE_YAW_PITCH_BANK, node)
                   for member, node, *_ in self.nodes]
        entries += [(f"sumo_vehicle{index}", "traffic", te.POSE_YAW, node)
                    for index, node in self.traffic_nodes]
        entries += [(f"pedestrian{index}", "pedestrian", te.POSE_YAW, node)
                    for index, node in self.pedestrian_nodes]
        records = []
        for target_id, target_class, pose, node in entries:
            try:
                records.append(te.target_record(target_id, target_class, pose, node))
            except Exception as error:  # report, never stop the scene over a size
                records.append({"id": target_id, "class": target_class, "pose": pose,
                                "type": node.getTypeName(), "bounds_min_m": None,
                                "bounds_max_m": None, "error": f"{type(error).__name__}: {error}"})
        te.write_truth_targets(RESULTS_DIR / te.FILE_NAME, records)
        return records

    def _planar_poses(self):
        """((x, y, z), (r00, r10)) of every tracked car and pedestrian: truth_values
        needs only the position and r00, r10 for the yaw."""
        get = self._get_pose
        poses = []
        for ref in self._planar_refs:
            p = get(ref, None)
            poses.append(((p[3], p[7], p[11]), (p[0], p[4])))
        return poses

    @staticmethod
    def _tracked_pose(node):
        """(position, orientation) from a tracked pose: a 4x4 row-major matrix."""
        p = node.getPose()
        return (p[3], p[7], p[11]), (p[0], p[1], p[2], p[4], p[5], p[6], p[8], p[9], p[10])

    def _fly(self, now: float) -> None:
        """Place every fleet member at its closed-form pose for simulation time ``now``.

        With truth on, the raw values are queued; the writer thread formats them.
        """
        if self.propeller_animation is not None:
            self.propeller_animation.apply(now)
        truth = self.truth_writer
        if truth:
            # Vehicle and sensor-head poses are read before this step's target
            # placement, traffic and pedestrians after it, as before.
            poses = [(node.getPosition(), node.getOrientation())
                     for _, node in self.truth_pose_nodes]
            # The pose the last step left, before this step's placement is queued.
            readbacks = [self._tracked_pose(node) for _, node, *_ in self.nodes]
            states = []
        for member, node, translation, rotation in self.nodes:
            state = member.state_at(now)
            translation.setSFVec3f(list(state.position_m))
            rotation.setSFRotation(list(state.axis_angle()))
            # Supervisor-owned target motion is the project's frozen policy: no
            # flight controller may fight the deterministic pose. Without this,
            # residual dynamics from the previous placement
            # fight the next one and the airframe visibly shakes.
            node.resetPhysics()
            if truth:
                states.append(state)
        if truth:
            planar = self._planar_poses()
            split = len(self.traffic_nodes)
            row = truth_values(now, poses, states, planar[:split], planar[split:], readbacks)
            truth(row)
            stream = self.truth_stream
            if stream is not None:
                stream(row, states)

    def run(self) -> None:
        enable_high_resolution_timer()  # 1 ms Windows timer for the wall pacer; no-op elsewhere
        mode = ("paced to real time" if self.paced
                else "UNPACED -- configured speeds do not correspond to wall time")
        print(f"[scene] {len(self.nodes)} {self.fleet.target_type} target(s), "
              f"{self.duration_s:g} s, {mode}, profile {self.timing_profile.name}")
        for member, *_ in self.nodes:
            print(f"[scene]   {member.member_id}: {member.description}")
        # Place the fleet before the first step so the opening frame already
        # shows the configured start pose rather than the world file's.
        self.run_start_ns = host_monotonic_ns()
        self._fly(0.0)
        step_index = 0
        invalidated: RunInvalidated | None = None
        while self.step(self.time_step_ms) != -1:
            self._fly(self.getTime())
            if self.pacing_active and self.pacer is not None:
                step_index += 1
                if step_index == 1:
                    self.pacer.start()
                recoveries = self.pacer.recoveries
                try:
                    self.pacer.wait_for(step_index)
                except RunInvalidated as error:
                    invalidated = invalidated or error
                    print(f"[scene] RUN INVALIDATED: {error}; recovery allowance "
                          f"({self.pacer.config.interruption_recovery_limit} within "
                          f"{self.pacer.config.interruption_recovery_window_ns / 1e9:g} s) used up.")
                    if not self.continue_after_pacing_invalidation:
                        break
                    print("[scene] visual scene: continuing unpaced.")
                    self.pacing_active = False
                else:
                    if self.pacer.recoveries > recoveries:
                        error = self.pacer.interruptions[-1]
                        invalidated = invalidated or error
                        print(f"[scene] RUN INVALIDATED: {error}; pacing resumed "
                              f"(recovery {self.pacer.recoveries}, at most "
                              f"{self.pacer.config.interruption_recovery_limit} within "
                              f"{self.pacer.config.interruption_recovery_window_ns / 1e9:g} s).",
                              flush=True)
            if self.getTime() >= self.duration_s:
                break
        self.run_end_ns = host_monotonic_ns()
        self._report(invalidated)

    def _report(self, invalidated: RunInvalidated | None) -> None:
        stream = None
        if self.truth_stream_sender is not None:
            stream = self.truth_stream_sender.close()
        truth = None
        if self.truth_file is not None:
            truth = self.truth_file.close()
            if not truth["complete"]:
                raise RuntimeError(
                    f"ground truth incomplete: {self.truth_file.path}, dropped "
                    f"{truth['dropped']} rows, writer error {truth['error']}")
        lines = [f"EO example: {self.scenario_name}",
                 f"pacing: {'paced' if self.paced else 'unpaced'}",
                 f"timing_profile: {self.timing_profile.name}",
                 f"simulation_step_ms: {self.time_step_ms}",
                 f"target_type: {self.fleet.target_type}",
                 f"targets: {len(self.nodes)}",
                 f"duration_s: {self.duration_s:g}",
                 f"completed_sim_time_s: {self.getTime():.6f}",
                 f"wall_elapsed_s: {(self.run_end_ns - self.run_start_ns) / 1e9:.6f}",
                 f"observed_realtime_factor: "
                 f"{self.getTime() / ((self.run_end_ns - self.run_start_ns) / 1e9):.6f}"]
        if self.pacer is not None:
            summary = self.pacer.summary()
            lines += [f"{key}: {value}" for key, value in sorted(summary.items())]
        if truth is not None:
            # The tracking analyser requires this: every queued truth row was written.
            lines += [f"ground_truth_rows: {truth['rows_written']}",
                      f"ground_truth_complete: {str(truth['complete']).lower()}"]
        if stream is not None:
            lines += [f"truth_stream_{key}: {value}" for key, value in stream.items()]
        if invalidated is not None:
            lines.append(f"INVALIDATED: {invalidated}")
        # This scene is NOT a scored run. Say so in the artifact itself so a
        # short smoke check cannot be mistaken for an acceptance result.
        lines.append("scored_acceptance_run: false")
        lines.append("note: example run; not a scored timing or tracking acceptance result")
        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        if self.pacer is not None:
            self.pacer.write_csv(RESULTS_DIR / "pacing.csv")
        (RESULTS_DIR / "scene_summary.txt").write_text(
            "\n".join(lines) + "\n", encoding="utf-8")
        print("[scene] complete")
        if os.environ.get("EO_SCENE_QUIT_ON_COMPLETE", "0").strip() == "1":
            self.simulationQuit(0)
        else:
            # Once the Supervisor stops writing poses the unpowered Mavics fall.
            self.simulationSetMode(self.SIMULATION_MODE_PAUSE)


if __name__ == "__main__":
    SceneSupervisor().run()
