"""Read a `--debug-tracking` run and refuse anything incomplete.

A run directory is the `--output` of `run_example.py --debug-tracking`:

    RUN/run.json, RUN/ground_truth.csv, RUN/truth_targets.json, RUN/scene_summary.txt
    RUN/operator/tracking_debug/{run.json, steps.csv, packets.csv, frames.csv, frame_metadata.csv}
    RUN/operator/{operator_summary.json, diagnostics.csv}   (optional evidence)

With more than one tower, each further tower's recording and operator summary
are under RUN/operator/<tower>/; `load_run(run_dir, tower)` reads that tower,
its prefixed frames and its `<tower>_sensor_head` truth columns.

Refused, with the reason: not a debug run, a missing file, a recording that is
still running or reports drops, writer errors or diagnostic length mismatches
(`recording.complete` false), CSV row counts that differ from the recorder's
written counts, truth that the scene did not report complete, or truth rows that
are not one per step.
"""
from __future__ import annotations

import csv
import json
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from .truth import FrameTree, Truth

DEBUG_DIR = Path("operator") / "tracking_debug"
RECORDED_FILES = ("steps", "packets", "frames", "frame_metadata")


class RunRefused(ValueError):
    """The run cannot be analysed; the message says why."""


@dataclass
class Table:
    """A CSV as named NumPy columns: numbers as float (NaN for empty), text as str arrays."""
    columns: dict[str, np.ndarray]
    rows: int

    def __getitem__(self, name: str) -> np.ndarray:
        return self.columns[name]

    def __contains__(self, name: str) -> bool:
        return name in self.columns

    def subset(self, mask: np.ndarray) -> "Table":
        return Table({k: v[mask] for k, v in self.columns.items()}, int(np.count_nonzero(mask)))


def read_table(path: Path, text: tuple[str, ...] = ()) -> Table:
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.reader(handle)
        try:
            header = next(reader)
        except StopIteration as error:
            raise RunRefused(f"{path} is empty (no header)") from error
        rows = list(reader)
    columns: dict[str, np.ndarray] = {}
    for index, name in enumerate(header):
        values = [row[index] if index < len(row) else "" for row in rows]
        if name in text:
            columns[name] = np.array(values, dtype=object)
        else:
            try:
                columns[name] = np.array([float(v) if v != "" else np.nan for v in values], float)
            except ValueError as error:
                raise RunRefused(f"{path}: column {name} is not numeric ({error})") from error
    return Table(columns, len(rows))


@dataclass
class LoopModel:
    model: dict[str, Any] | None
    source: str            # "recorded", "reconstructed", "none" or "unavailable"
    note: str | None = None


@dataclass
class Run:
    run_dir: Path
    launcher: dict[str, Any]
    recording: dict[str, Any]
    step_s: float
    steps: Table
    packets: Table
    frames: Table
    frame_metadata: Table
    truth: Truth
    operator_summary: dict[str, Any] | None
    rejected_datagrams: Counter
    loop_model: LoopModel
    notes: list[str] = field(default_factory=list)
    #: (simulation time s, reason) of each undecodable datagram, for the report.
    rejected_datagram_times: list[tuple[float, str]] = field(default_factory=list)
    #: The analysed tower (None: a recording from before towers were named) and
    #: the prefix of its frames in sensor_geometry ("" for the first tower).
    tower: str | None = None
    frame_prefix: str = ""
    #: A riding tower's carrying joints (`mount:pan`, `mount:tilt`) at each step,
    #: from the carrying tower's recording; None when the tower rides nothing or
    #: that recording is missing.
    mount_angles: dict[str, np.ndarray] | None = None

    @property
    def controller(self) -> str:
        return str(self.recording.get("controller"))

    @property
    def diagnostic_fields(self) -> tuple[str, ...]:
        return tuple(self.recording.get("diagnostic_fields") or ())

    def camera_size(self, camera_id: int) -> tuple[int, int]:
        model = self.recording["camera_models"][str(int(camera_id))]
        return int(model["width_px"]), int(model["height_px"])


def _json(path: Path, what: str) -> dict[str, Any]:
    if not path.is_file():
        raise RunRefused(f"{what} is missing: {path}")
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except ValueError as error:
        raise RunRefused(f"{path} is not valid JSON: {error}") from error
    if not isinstance(document, dict):
        raise RunRefused(f"{path} is not a JSON object")
    return document


def _check_recording(recording: dict[str, Any], debug_dir: Path) -> None:
    state = recording.get("recording") or {}
    if state.get("state") == "recording":
        raise RunRefused("the recording never finished (run.json still says \"recording\"): "
                         "the run is still going or the tower stopped without closing it")
    if state.get("complete") is not True:
        problems = []
        for name, stats in (state.get("recorders") or {}).items():
            if not stats.get("complete"):
                problems.append(f"{name}: {stats.get('dropped', '?')} dropped, "
                                f"writer error {stats.get('error')!r}")
        if state.get("diagnostic_length_mismatches"):
            problems.append(f"{state['diagnostic_length_mismatches']} controller diagnostics rows "
                            "had the wrong length")
        raise RunRefused("the recording is incomplete (recording.complete is not true): "
                         + ("; ".join(problems) or "no statistics"))
    for name in RECORDED_FILES:
        path = debug_dir / f"{name}.csv"
        if not path.is_file():
            raise RunRefused(f"recorded file is missing: {path}")


def _check_rows(table: Table, name: str, recording: dict[str, Any]) -> None:
    stats = (recording.get("recording") or {}).get("recorders", {}).get(name)
    if stats is not None and stats.get("rows_written") != table.rows:
        raise RunRefused(f"{name}.csv has {table.rows} rows but the recorder wrote "
                         f"{stats.get('rows_written')}: the file was truncated or edited")


def _truth_complete(run_dir: Path, truth: Truth) -> str | None:
    summary = run_dir / "scene_summary.txt"
    if not summary.is_file():
        raise RunRefused(f"{summary} is missing: the scene did not finish, so its truth "
                         "completeness is unknown")
    values = dict(line.split(": ", 1) for line in summary.read_text(encoding="utf-8").splitlines()
                  if ": " in line)
    if "ground_truth_complete" not in values:
        # Older runs: the scene raises before writing its summary when truth rows were
        # dropped, so a summary means complete truth; the row count cannot be checked.
        return "scene_summary.txt predates ground_truth_complete; truth completeness taken " \
               "from the summary's existence (the scene refuses to write it otherwise)"
    if values["ground_truth_complete"].strip() != "true":
        raise RunRefused("the scene reports incomplete ground truth")
    rows = int(values.get("ground_truth_rows", "-1"))
    if rows != truth.count:
        raise RunRefused(f"ground_truth.csv has {truth.count} rows but the scene wrote {rows}")
    return None


def _rejected(path: Path, stream: str = "command_channel") -> tuple[Counter, list[tuple[float, str]]]:
    reasons: Counter = Counter()
    times: list[tuple[float, str]] = []
    if not path.is_file():
        return reasons, times
    with path.open(newline="", encoding="utf-8") as handle:
        for row in csv.DictReader(handle):
            if row.get("event") == "network_command_rejected" and row.get("stream") == stream:
                reason = (row.get("detail") or "").split(":", 1)[0] or "unknown"
                reasons[reason] += 1
                try:
                    times.append((float(row.get("sim_time_s") or "nan"), reason))
                except ValueError:
                    pass
    return reasons, times


def _loop_model(recording: dict[str, Any], notes: list[str]) -> LoopModel:
    if "loop_model" in recording:
        if recording["loop_model"] is not None:
            return LoopModel(recording["loop_model"], "recorded")
        error = recording.get("loop_model_error")
        if error:
            return LoopModel(None, "unavailable", f"loop_model() failed in the tower: {error}")
        return LoopModel(None, "none", "the controller provides no loop_model()")
    return reconstruct_loop_model(recording, notes)


def reconstruct_loop_model(recording: dict[str, Any], notes: list[str]) -> LoopModel:
    """Older runs: rebuild the controller from run.json and ask it for its model."""
    from types import MappingProxyType

    from eo_tracking.config import ControllerChoice, TrackingConfig
    from eo_tracking.controller import (CameraModel, ControllerSetup, describe_loop_model,
                                        resolve_controller_class)
    try:
        tracking = dict(recording["tracking_config"])
        choice = tracking.pop("controller")
        config = TrackingConfig(controller=ControllerChoice(choice["spec"], choice["settings"]),
                                **tracking)
        cameras = {int(k): CameraModel(**v) for k, v in recording["camera_models"].items()}
        setup = ControllerSetup(MappingProxyType(dict(recording["controller_settings"] or {})),
                                config, float(recording["step_s"]), MappingProxyType(cameras),
                                (recording["motors"]["pan"]["max_rate_rad_s"],
                                 recording["motors"]["tilt"]["max_rate_rad_s"]))
        cls = resolve_controller_class(str(recording["controller"]))
        controller = cls(setup)
    except Exception as error:
        return LoopModel(None, "unavailable",
                         f"run.json has no loop_model and the controller could not be rebuilt "
                         f"offline: {type(error).__name__}: {error}")
    model, error = describe_loop_model(controller)
    if error:
        return LoopModel(None, "unavailable", f"rebuilt controller's loop_model() failed: {error}")
    if model is None:
        return LoopModel(None, "none", "the controller provides no loop_model()")
    notes.append("run.json predates the recorded loop_model; it was rebuilt offline from the "
                 "recorded controller class and settings")
    return LoopModel(model, "reconstructed")


def recorded_towers(run_dir: Path) -> dict[str, Path]:
    """Tower name -> its tracking_debug directory, the first tower first. A recording
    from before towers were named is listed as "tower_a"."""
    run_dir = Path(run_dir)
    towers: dict[str, Path] = {}
    first = run_dir / DEBUG_DIR
    if (first / "run.json").is_file():
        try:
            name = json.loads((first / "run.json").read_text(encoding="utf-8")).get("tower")
        except (OSError, ValueError):
            name = None
        towers[str(name or "tower_a")] = first
    for path in sorted((run_dir / "operator").glob(f"*/{DEBUG_DIR.name}/run.json")):
        towers.setdefault(path.parent.parent.name, path.parent)
    return towers


def load_run(run_dir: Path, tower: str | None = None) -> Run:
    """`tower`: the tower to analyse (default: the first tower's recording)."""
    run_dir = Path(run_dir)
    launcher = _json(run_dir / "run.json", "the launcher's run.json")
    if launcher.get("debug_tracking") is not True:
        raise RunRefused(f"{run_dir} is not a --debug-tracking run (run.json debug_tracking "
                         "is not true)")
    debug_dir = run_dir / DEBUG_DIR
    if tower is not None:
        towers = recorded_towers(run_dir)
        if tower not in towers:
            raise RunRefused(f"{run_dir} has no tracking recording for tower {tower!r}; "
                             f"recorded towers: {', '.join(towers) or 'none'}")
        debug_dir = towers[tower]
    recording = _json(debug_dir / "run.json", "the tower's tracking debug run.json")
    # Recordings made before per-tower analysis lack the tower fields: a recording under
    # operator/<tower>/ is then that copied tower's (prefix "<tower>/").
    first = debug_dir == run_dir / DEBUG_DIR
    tower_name = recording.get("tower") or tower
    frame_prefix = recording.get("frame_prefix")
    if frame_prefix is None:
        frame_prefix = "" if first else f"{tower_name}/"
    truth_head = recording.get("truth_head") or ("sensor_head" if first else f"{tower_name}_sensor_head")
    _check_recording(recording, debug_dir)
    step_s = float(recording["step_s"])
    tables = {
        "steps": read_table(debug_dir / "steps.csv", ("mode", "authority_reason", "reset_events")),
        "packets": read_table(debug_dir / "packets.csv", ("kind", "outcome", "reason")),
        "frames": read_table(debug_dir / "frames.csv"),
        "frame_metadata": read_table(debug_dir / "frame_metadata.csv"),
    }
    for name, table in tables.items():
        _check_rows(table, name, recording)
    if not (run_dir / "ground_truth.csv").is_file():
        raise RunRefused(f"{run_dir / 'ground_truth.csv'} is missing")
    try:
        truth = Truth(run_dir, step_s, head=truth_head)
    except ValueError as error:
        raise RunRefused(str(error)) from error
    notes: list[str] = []
    note = _truth_complete(run_dir, truth)
    if note:
        notes.append(note)
    steps = tables["steps"]
    if steps.rows and truth.time[-1] + 1e-9 < float(np.nanmax(steps["sim_time_s"])):
        raise RunRefused("ground truth ends before the tower recording")
    summary_path = debug_dir.parent / "operator_summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else None
    if summary is None:
        notes.append(f"{summary_path.relative_to(run_dir).as_posix()} is missing: "
                     "controller error counts unknown")
    # diagnostics.csv is vehicle-wide; a copied tower's tracker port logs as tower_b/command_channel.
    rejected, rejected_times = _rejected(run_dir / "operator" / "diagnostics.csv",
                                         frame_prefix + "command_channel")
    mount_angles = _mount_angles(run_dir, recording, frame_prefix, steps, notes)
    return Run(run_dir, launcher, recording, step_s, steps, tables["packets"], tables["frames"],
               tables["frame_metadata"], truth, summary, rejected, _loop_model(recording, notes),
               notes, rejected_times, tower_name, frame_prefix, mount_angles)


def _mount_angles(run_dir: Path, recording: dict, prefix: str, steps: Table,
                  notes: list[str]) -> dict[str, np.ndarray] | None:
    """A riding tower's carrying pan and tilt at each of its steps, read from the
    carrying tower's recording (both towers step together; interpolated by time)."""
    try:
        tree = FrameTree.from_run(recording)
        view = tree.for_tower(prefix)
    except ValueError:
        return None
    if not view.mount_joints:
        return None
    carrier = str(tree.frames[f"{prefix}tower_base"]["parent"])
    carrier_prefix = carrier[:-len("sensor_head")] if carrier.endswith("sensor_head") else None
    for name, directory in recorded_towers(run_dir).items():
        try:
            other = json.loads((directory / "run.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if other.get("frame_prefix") == carrier_prefix and (directory / "steps.csv").is_file():
            table = read_table(directory / "steps.csv", ("mode", "authority_reason", "reset_events"))
            time = np.asarray(table["sim_time_s"], float)
            return {f"mount:{joint}": np.interp(steps["sim_time_s"], time, np.asarray(table[f"{joint}_rad"], float))
                    for joint in ("pan", "tilt")}
    notes.append(f"this tower rides {carrier!r}, but that tower's recording is missing: "
                 "its encoder check is skipped")
    return None
