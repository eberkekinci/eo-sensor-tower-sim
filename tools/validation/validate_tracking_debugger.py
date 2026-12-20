#!/usr/bin/env python3
"""Validation matrix for the tracking debugger: inject each known tracker fault with the oracle
tracker and check that the analyser names it.

Per case (one fault per run, plus a no-fault baseline):
1. launch its own simulator headless (`single_drone --truth-stream`; the target-switch case
   uses `multi_drone`, without the re-acquisitions of step 3), refusing if another simulator or client holds the ports
   ("SIMULATOR DID NOT START" if the launcher's success line never appears);
2. run the oracle tracker on camera 1 with the fault (`--output RUN/oracle`);
3. re-acquire every CYCLE seconds over OP1 (MODE MANUAL and CENTER, then MODE TRACKER once
   centred), so the true bearing moves and the camera turns independently of the target: the
   analyser judges
   scale, lag and feedforward camera rotation only then;
4. analyse the run and score it: the baseline must have no tracker finding and a small
   settled true error; each fault must be the top tracker finding (the drop case: no tracker
   finding, and the measurement coverage near 1 - P).

With several towers it runs on the tower that carries camera 1: that tower's OP1 port
and its analysis (`tracking_analysis_<tower>/` for a tower after the first).

Writes OUTPUT/matrix.json and OUTPUT/matrix.md after every case. Resumable: a case with a
result.json is skipped, an interrupted one gets a new attempt directory (output directories
are never reused).

Usage:
  python tools/validation/validate_tracking_debugger.py --output outputs/<dir>
  python tools/validation/validate_tracking_debugger.py --output outputs/<dir> --cases baseline,fov_deg
  python tools/validation/validate_tracking_debugger.py --list
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project  # noqa: E402
bootstrap_project(ROOT)
sys.path.insert(0, str(ROOT / "examples"))
sys.path.insert(0, str(ROOT / "tools" / "validation"))

#: Settled true-error RMS the baseline may show, px (config/tracking_analysis.json settle_band_px).
BASELINE_RMS_PX = 3.0
#: Measurement coverage tolerance of the drop case.
COVERAGE_TOLERANCE = 0.05
DURATION_S = 40.0
CYCLE_S = 8.0
CENTRED_DEG = 0.3
CENTRE_TIMEOUT_S = 4.0
START_TIMEOUT_S = 120.0
TRACI_PORT = 8873


@dataclass(frozen=True)
class Case:
    name: str
    faults: tuple[str, ...]
    expected: str | None            # top tracker finding; None: no tracker finding
    world: str = "single_drone"
    target: str | None = None       # the oracle's starting target; the analysis is never told it
    coverage: float | None = None   # expected measurement coverage (drop case)
    reacquire: bool = True          # OP1 re-acquisition cycles


def switch_plan(root: Path = ROOT) -> tuple[str, str, float]:
    """(first, second, time) for the target-switch case: the first multi_drone moment after
    10 s when the two closest drones are both in front of camera 1 (home pose) and within
    15 deg of each other, so the second is inside the image once the tower follows the first."""
    import numpy as np
    from eo_scenarios.targets import load_fleet
    members = load_fleet(root, "multi_drone").members
    best = None
    for t in np.arange(10.0, 30.0, 0.1):
        for i, a in enumerate(members):
            for b in members[i + 1:]:
                pa, pb = (np.array(m.state_at(float(t)).position_m) - [0.0, 0.0, 1.0] for m in (a, b))
                angle = math.degrees(math.acos(np.clip(pa @ pb / np.linalg.norm(pa) / np.linalg.norm(pb), -1, 1)))
                if angle < 15.0 and (best is None or t < best[2]):
                    best = (a.member_id, b.member_id, float(round(t, 1)))
        if best is not None:
            break
    if best is None:
        raise RuntimeError("multi_drone has no moment with two drones within 15 deg between 10 and 30 s")
    return best


def cases() -> list[Case]:
    return [
        Case("baseline", (), None),
        Case("fov_deg", ("fov_deg=52",), "tracker.fov_scale"),
        Case("vertical_uses_height", ("vertical_uses_height=1",), "tracker.axis_scale_mismatch"),
        Case("bias_px", ("bias_px=8,-5",), "tracker.bias"),
        Case("noise_px", ("noise_px=3",), "tracker.noise"),
        Case("flip_x", ("flip=x",), "tracker.sign_flip"),
        Case("capture_shift_ms", ("capture_shift_ms=-24",), "tracker.capture_time_mismatch"),
        Case("extra_latency_ms", ("extra_latency_ms=100",), "tracker.latency_high"),
        Case("drop_fraction", ("drop_fraction=0.3",), None, coverage=0.7),
        Case("ff_units_rad", ("ff_units=rad",), "tracker.ff_units"),
        Case("ff_units_px", ("ff_units=px",), "tracker.ff_units"),
        Case("ff_scale", ("ff_scale=1.5",), "tracker.ff_scale"),
        Case("ff_sign", ("ff_sign=-1",), "tracker.ff_sign"),
        Case("ff_camera_rotation", ("ff_camera_rotation=1",), "tracker.ff_camera_rotation"),
        # No re-acquisition cycles: from the home pose the multi_drone targets leave camera 1's view, so a
        # CENTER would clear the track and the switch would become a new acquisition instead.
        Case("switch_target", ("switch_target_at_s",), "tracker.target_switch", world="multi_drone",
             reacquire=False),
    ]


def resolve(case: Case) -> Case:
    """Fill in the target-switch fault from the fleet model."""
    if case.name != "switch_target":
        return case
    first, second, at = switch_plan()
    return Case(case.name, (f"switch_target_at_s={at:g},{second}",), case.expected, case.world, first,
                reacquire=case.reacquire)


# ------------------------------------------------------------------ scoring
def score(case: Case, document: dict[str, Any]) -> dict[str, Any]:
    """Pass/fail of one analysed case (findings.json document)."""
    tracker = [f for f in document["findings"] if f["link"] == "tracker"]
    top = tracker[0]["id"] if tracker else None
    metrics = document.get("metrics", {})
    outcome = metrics.get("outcome", {})
    offsets = (outcome.get("steady_offset_px") or {})
    rms = [outcome.get("rms_x_px"), outcome.get("rms_y_px")]
    coverage = (metrics.get("input_health") or {}).get("measurement_coverage")
    checks: dict[str, bool] = {"tracked": document["run"].get("tracked_target") is not None}
    if case.expected is None:
        checks["no_tracker_finding"] = top is None
    else:
        checks["top_tracker_finding"] = top == case.expected
    settled_rms = outcome.get("settled_rms_px") or {}
    if case.name == "baseline":
        settled = [v for v in settled_rms.values() if v is not None]
        checks["settled_error_small"] = bool(settled) and max(settled) <= BASELINE_RMS_PX
    if case.coverage is not None:
        checks["coverage"] = coverage is not None and abs(coverage - case.coverage) <= COVERAGE_TOLERANCE
    return {"case": case.name, "faults": list(case.faults), "expected": case.expected, "top_tracker_finding": top,
            "tracker_findings": [f["id"] for f in tracker], "verdict": document["verdict"]["sentence"],
            "true_error_rms_px": rms, "settled_rms_px": settled_rms, "steady_offset_px": offsets, "measurement_coverage": coverage,
            "skipped": [s["check"] for s in document.get("skipped_checks", [])],
            "checks": checks, "passed": all(checks.values())}


def markdown(results: list[dict[str, Any]], total_s: float | None) -> str:
    lines = ["# Tracking debugger validation matrix", "",
             "| Case | Fault | Expected top tracker finding | Got | Coverage | Pass |", "|---|---|---|---|---|---|"]
    for r in results:
        lines.append(f"| {r['case']} | {', '.join(r['faults']) or '—'} | {r['expected'] or 'none'} | "
                     f"{r['top_tracker_finding'] or 'none'} | "
                     f"{'' if r['measurement_coverage'] is None else format(r['measurement_coverage'], '.3f')} | "
                     f"{'yes' if r['passed'] else 'NO'} |")
    passed = sum(r["passed"] for r in results)
    lines += ["", f"{passed} of {len(results)} cases passed."]
    if total_s is not None:
        lines.append(f"Simulator time for this invocation: {total_s/60:.1f} min wall.")
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------ running
@dataclass(frozen=True)
class Tower:
    """The tower the matrix runs on: the one that carries camera 1."""
    name: str = "tower_a"
    first: bool = True
    port_block: int = 0
    shift: int = 0
    operator_port: int = 5800

    @property
    def started_line(self) -> str:
        """The launcher's log line that says this tower's OP1 is listening."""
        return "[operator] OP1 manual on" if self.first else f"[operator] {self.name}: OP1 manual on"


def camera1_tower(root: Path = ROOT) -> Tower:
    from eo_acquisition.config_loader import camera_tower, load_layout
    from eo_network.config import load_network_config
    spec = camera_tower(root, ["cam1"], "validate_tracking_debugger.py (the oracle runs on cam1)")
    operator = json.loads((root / "config/operator.json").read_text(encoding="utf-8"))["port"]
    ports = load_network_config(root).tower_ports(spec.port_block, int(operator))
    return Tower(spec.name, spec.name == load_layout(root).towers[0].name, spec.port_block,
                 ports.operator_port - int(operator), ports.operator_port)


def busy(tower: Tower = Tower()) -> str | None:
    from run_tracking_smoke import busy_ports
    ports = busy_ports(tower.shift)
    webots = []
    if sys.platform != "win32":
        # Process names only: a full-command-line match (pgrep -f) also finds any shell whose
        # command text mentions webots, such as the one that started this tool.
        listing = subprocess.run(["ps", "-eo", "pid=,comm="], capture_output=True, text=True).stdout
        webots = [line.split()[0] for line in listing.splitlines()
                  if len(line.split()) == 2 and line.split()[1].lower().startswith("webots")]
    if ports or webots:
        return f"ports {ports} busy, webots processes {webots}: another simulator or client is running"
    return None


def wait_traci_free(timeout_s: float = 120.0) -> None:
    """SUMO's TraCI port can linger in TIME_WAIT after a city run."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        probe = socket.socket()
        try:
            probe.bind(("127.0.0.1", TRACI_PORT))
            return
        except OSError:
            time.sleep(0.5)
        finally:
            probe.close()


def run_case(case: Case, directory: Path, *, duration_s: float, cycle_s: float, seed: int,
             reacquire: bool = True, tower: Tower = Tower()) -> Path:
    """One simulator run with the oracle; returns the run directory (analysed)."""
    from client_common import OperatorPeer
    wait_traci_free()
    problem = busy(tower)
    if problem:
        raise SystemExit(f"refusing to launch {case.name}: {problem}")
    run_dir = directory / "run"
    directory.mkdir(parents=True, exist_ok=False)
    launcher = (directory / "launcher.txt").open("w", encoding="utf-8")
    sim = subprocess.Popen([sys.executable, "scripts/run_example.py", case.world, "--truth-stream", "--headless",
                            "--quit", "--duration", f"{duration_s + 5:g}", "--output", str(run_dir)],
                           cwd=ROOT, stdout=launcher, stderr=subprocess.STDOUT)
    oracle = peer = None
    try:
        deadline, started = time.monotonic() + START_TIMEOUT_S, False
        while time.monotonic() < deadline and sim.poll() is None and not started:
            log = run_dir / "webots.log"
            started = log.exists() and tower.started_line in log.read_text(encoding="utf-8", errors="replace")
            time.sleep(0.3)
        if not started:
            raise SystemExit(f"SIMULATOR DID NOT START ({case.name}; see {directory / 'launcher.txt'})")
        command = [sys.executable, "scripts/run_oracle_tracker.py", "--camera", "1", "--seconds", f"{duration_s:g}",
                   "--output", str(run_dir / "oracle"), "--seed", str(seed)]
        if case.target:
            command += ["--target", case.target]
        for fault in case.faults:
            command += ["--fault", fault]
        oracle = subprocess.Popen(command, cwd=ROOT, stdout=(directory / "oracle.txt").open("w", encoding="utf-8"),
                                  stderr=subprocess.STDOUT)
        host = json.loads((ROOT / "config/operator.json").read_text(encoding="utf-8"))["bind_host"]
        peer = OperatorPeer((host, tower.operator_port))
        events: list[dict[str, Any]] = []
        next_cycle, centring_since, next_ping = cycle_s, None, 0.0
        while oracle.poll() is None and sim.poll() is None:
            status = peer.poll() or {}
            now = status.get("sim_time_s")
            if time.monotonic() >= next_ping:      # OP1 heartbeat: CENTER needs a connected operator
                peer.send("PING")
                next_ping = time.monotonic() + 0.05
            if reacquire and now is not None:
                if centring_since is None and now >= next_cycle:
                    # CENTER is a manual command: the tower must be in MANUAL first.
                    peer.send("MODE", "MANUAL")
                    peer.send("CENTER")
                    centring_since = now
                    events.append({"sim_s": now, "event": "MODE MANUAL + CENTER", "pan_deg": status.get("pan_deg"),
                                   "tilt_deg": status.get("tilt_deg")})
                elif centring_since is not None:
                    centred = (abs(status.get("pan_deg") or 99) < CENTRED_DEG
                               and abs(status.get("tilt_deg") or 99) < CENTRED_DEG)
                    if (centred and now - centring_since > 0.3) or now - centring_since > CENTRE_TIMEOUT_S:
                        peer.send("MODE", "TRACKER")
                        events.append({"sim_s": now, "event": "MODE TRACKER", "centred": centred})
                        centring_since, next_cycle = None, next_cycle + cycle_s
            time.sleep(0.005)
        (directory / "op1_events.json").write_text(json.dumps(events, indent=2) + "\n", encoding="utf-8")
        peer.close()
        peer = None
        oracle.wait(60)
        sim.wait(300)
    finally:
        if peer is not None:
            peer.close()
        if oracle is not None and oracle.poll() is None:
            oracle.terminate()
            oracle.wait(30)
        if sim.poll() is None:
            sim.terminate()
            sim.wait(30)
        launcher.close()
    from eo_debug.analysis.pipeline import analyse
    # As a user would: the analysis does not know the intended target.
    analyse(run_dir, tower=None if tower.first else tower.name)
    return run_dir


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path, help="matrix directory (created, or resumed)")
    parser.add_argument("--cases", help="comma-separated case names (default: all)")
    parser.add_argument("--duration", type=float, default=DURATION_S, help="oracle seconds per run")
    parser.add_argument("--cycle", type=float, default=CYCLE_S, help="seconds between OP1 re-acquisitions")
    parser.add_argument("--no-reacquire", action="store_true", help="no OP1 re-acquisitions (one acquisition only)")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--list", action="store_true", help="print the cases and exit")
    args = parser.parse_args()
    all_cases = cases()
    if args.list:
        for c in all_cases:
            print(f"{c.name:22} {c.world:13} {', '.join(c.faults) or '(none)':28} -> {c.expected or 'no tracker finding'}")
        return 0
    if args.output is None:
        parser.error("--output is required")
    from eo_acquisition.config_loader import ConfigError
    try:
        tower = camera1_tower()
    except ConfigError as error:
        raise SystemExit(str(error)) from None
    print(f"running on {tower.name} (port block {tower.port_block})", flush=True)
    names = [n.strip() for n in args.cases.split(",")] if args.cases else [c.name for c in all_cases]
    unknown = sorted(set(names) - {c.name for c in all_cases})
    if unknown:
        parser.error(f"unknown cases {unknown}; see --list")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    from eo_debug.analysis.pipeline import RunRefused
    start = time.monotonic()
    for case in (c for c in all_cases if c.name in names):
        case_dir = output / "cases" / case.name
        if (case_dir / "result.json").is_file():
            print(f"{case.name}: done earlier, skipped", flush=True)
            continue
        case = resolve(case)
        attempt = 1
        while (case_dir / f"attempt{attempt}").exists():
            attempt += 1
        directory = case_dir / f"attempt{attempt}"
        t0 = time.monotonic()
        print(f"{case.name}: {', '.join(case.faults) or 'no fault'} on {case.world} -> {directory}", flush=True)
        try:
            run_dir = run_case(case, directory, duration_s=args.duration, cycle_s=args.cycle, seed=args.seed,
                               reacquire=case.reacquire and not args.no_reacquire, tower=tower)
            from eo_debug.analysis.pipeline import output_dir
            analysis = output_dir(run_dir, None if tower.first else tower.name)
            document = json.loads((analysis / "findings.json").read_text(encoding="utf-8"))
            result = score(case, document)
        except RunRefused as error:
            result = {"case": case.name, "faults": list(case.faults), "expected": case.expected,
                      "top_tracker_finding": None, "tracker_findings": [], "verdict": f"run refused: {error}",
                      "true_error_rms_px": None, "steady_offset_px": None, "measurement_coverage": None,
                      "skipped": [], "checks": {"analysed": False}, "passed": False}
        result.update({"attempt": attempt, "tower": tower.name, "world": case.world, "target": case.target, "reacquire": case.reacquire,
                       "run_dir": str(directory / "run"), "wall_s": round(time.monotonic() - t0, 1)})
        case_dir.mkdir(parents=True, exist_ok=True)
        (case_dir / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(f"  {'PASS' if result['passed'] else 'FAIL'}: top tracker finding {result['top_tracker_finding']} "
              f"(expected {result['expected']}); {result['wall_s']:.0f} s", flush=True)
        results = [json.loads(p.read_text(encoding="utf-8")) for p in
                   (output / "cases" / c.name / "result.json" for c in all_cases) if p.is_file()]
        (output / "matrix.json").write_text(json.dumps({"results": results}, indent=2) + "\n", encoding="utf-8")
        (output / "matrix.md").write_text(markdown(results, time.monotonic() - start), encoding="utf-8")
    print(f"total {(time.monotonic() - start)/60:.1f} min; see {output / 'matrix.md'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
