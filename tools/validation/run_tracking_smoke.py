#!/usr/bin/env python3
"""Real-run tracking smoke: the operator station tracking the single_drone target.

The headless operator station acquires its centred box on the first frame it
receives. At the tower's home pose the single_drone target flies about 17 deg
above camera 1's centre and spans about 9 px there, so a plain headless run
tracks scenery. This tool makes it track the drone:

1. launches its own `single_drone --debug-tracking` simulator (refusing if the
   simulator or client ports are taken; "SIMULATOR DID NOT START" otherwise);
2. aims camera 3 (8 deg, where the drone spans about 90 px) at the drone's +y
   turn point with OP1 1-degree nudges, computed from the scenario's fleet model
   and the configured tower geometry;
3. gives the tower explicit tracker authority (OP1 MODE TRACKER: manual nudges
   disarm automatic acquisition);
4. starts the headless operator station on camera 3 just before the drone dwells
   at that point, so its centred box holds the drone;
5. analyses the run with the tracking analyser.

With more than one tower it uses the tower that carries camera 3: that tower's
OP1 port, station (`--tower`) and analysis (`--tower`).

Usage:
  python tools/validation/run_tracking_smoke.py --output outputs/<new_dir>
  python tools/validation/run_tracking_smoke.py --output outputs/<new_dir> \\
      --track-controller eo_tracking.example_controller:ProportionalController \\
      --track-controller-settings config/controllers/example_proportional.json

Writes <dir>/run (the simulator run, with tracking_analysis/) and <dir>/station.
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project  # noqa: E402
bootstrap_project(ROOT)
sys.path.insert(0, str(ROOT / "examples"))

SCENARIO = "single_drone"
CAMERA = "cam3"
CAMERA_ID = 3
#: Simulator and client ports: a bind that fails means another simulator or client.
PORTS = (5600, 5601, 5602, 5603, 5604, 5605, *range(5710, 5720), 5800, 5820)
AIM_START_S = 2.0
NUDGE_INTERVAL_S = 0.2
AIM_SETTLE_S = 3.0
ACQUIRE_LEAD_S = 0.2          # the station acquires about 0.25 s after it starts
STATION_SECONDS = 50.0


def camera_tower(root: Path = ROOT) -> tuple:
    """(tower spec, port shift) of the tower that carries camera 3."""
    import yaml
    from eo_acquisition.config_loader import camera_tower as carrying
    tower = carrying(root, [CAMERA], "run_tracking_smoke.py (it tracks on cam3)")
    network = yaml.safe_load((root / "config/network.yaml").read_text(encoding="utf-8"))["network"]
    return tower, tower.port_block * int(network.get("port_block_step", 1000))


def busy_ports(shift: int = 0) -> list[int]:
    busy = []
    for port in (*PORTS, *(port + shift for port in (*range(5710, 5715), 5800, 5820) if shift)):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(("127.0.0.1", port))
        except OSError:
            busy.append(port)
        finally:
            sock.close()
    return busy


def aim_plan(root: Path = ROOT, frame_prefix: str = "") -> dict:
    """Nudges that point camera 3 at the target's +y turn point, and its next dwell.

    The turn point and dwell come from the scenario's closed-form fleet model; the
    camera origin is camera 3's configured mount at the tower's home pose. OP1
    nudges move 1 deg: pan +1 is left, tilt -1 is up.
    """
    from eo_runtime.geometry import load_tower_geometry
    from eo_scenarios.targets import load_fleet
    member = load_fleet(root, SCENARIO).members[0]
    times = [i*0.008 for i in range(int(60/0.008))]
    states = [member.state_at(t) for t in times]
    turn = max(states, key=lambda s: s.position_m[1]).position_m
    frames = {f.name: f for f in load_tower_geometry(root).frames}
    origin, name = [0.0, 0.0, 0.0], frame_prefix + CAMERA
    while name != "vehicle":           # home pose: no joint rotation, static translations add up
        frame = frames[name]
        origin = [a + b for a, b in zip(origin, frame.translation_m)]
        name = frame.parent
    dx, dy, dz = (t - o for t, o in zip(turn, origin))
    pan = math.degrees(math.atan2(dy, dx))
    elevation = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    nudges = [("pan", "1")]*round(pan) + [("tilt", "-1")]*round(elevation)
    ready = AIM_START_S + NUDGE_INTERVAL_S*len(nudges) + AIM_SETTLE_S
    # The first dwell at the turn point (speed near zero there) after aiming.
    dwell = next(t for t, s in zip(times, states)
                 if t > ready and s.speed_m_s < 0.2 and abs(s.position_m[1] - turn[1]) < 0.05)
    return {"turn_point_m": list(turn), "pan_deg": pan, "elevation_deg": elevation,
            "nudges": nudges, "dwell_s": dwell, "station_at_s": dwell - ACQUIRE_LEAD_S}


def station_config(output: Path) -> Path:
    """The station's configuration with camera 3 selected at startup."""
    import yaml
    source = ROOT / "example_apps/tracker/config/tracker.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data["tracker"]["ui"]["initial_selected_camera"] = CAMERA_ID
    path = output / "station_config.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path, required=True, help="a new directory for this smoke run")
    parser.add_argument("--track-controller", help="MODULE:CLASS (passed to run_example.py)")
    parser.add_argument("--track-controller-settings", help="settings JSON (passed to run_example.py)")
    args = parser.parse_args()
    from eo_acquisition.config_loader import ConfigError, require_cameras
    try:
        require_cameras(ROOT, ['cam3'], 'run_tracking_smoke.py (it tracks on cam3)')
    except ConfigError as error:
        raise SystemExit(str(error)) from None
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    tower, shift = camera_tower()
    busy = busy_ports(shift)
    if busy:
        raise SystemExit(f"ports {busy} are in use: another simulator or client is running")
    plan = aim_plan(frame_prefix=tower.frame_prefix)
    print(f"aim camera 3 ({tower.name}) at {plan['turn_point_m']}: {plan['pan_deg']:.1f} deg left, "
          f"{plan['elevation_deg']:.1f} deg up; station at sim {plan['station_at_s']:.2f} s", flush=True)
    run_dir, station_dir = output / "run", output / "station"
    extra = []
    if args.track_controller:
        extra += ["--track-controller", args.track_controller]
    if args.track_controller_settings:
        extra += ["--track-controller-settings", args.track_controller_settings]
    duration = math.ceil(plan["station_at_s"] + STATION_SECONDS + 5)
    launcher_log = (output / "launcher.txt").open("w", encoding="utf-8")
    sim = subprocess.Popen([sys.executable, "scripts/run_example.py", SCENARIO, "--debug-tracking", "--headless",
                            "--quit", "--duration", str(duration), "--output", str(run_dir), *extra],
                           cwd=ROOT, stdout=launcher_log, stderr=subprocess.STDOUT)
    from client_common import OperatorPeer
    peer = station = None
    try:
        deadline = time.monotonic() + 120
        started = False
        while time.monotonic() < deadline and sim.poll() is None and not started:
            log = run_dir / "webots.log"
            started = log.exists() and "[operator] OP1 manual on" in log.read_text(encoding="utf-8", errors="replace")
            time.sleep(0.3)
        if not started:
            raise SystemExit("SIMULATOR DID NOT START")
        print("simulator started", flush=True)
        host = json.loads((ROOT / "config/operator.json").read_text(encoding="utf-8"))["bind_host"]
        peer = OperatorPeer((host, json.loads((ROOT / "config/operator.json").read_text(
            encoding="utf-8"))["port"] + shift))
        nudges = [(AIM_START_S + NUDGE_INTERVAL_S*i, axis, sign) for i, (axis, sign) in enumerate(plan["nudges"])]
        config = station_config(output)
        mode_sent, launched, next_ping, now = False, None, 0.0, None
        while sim.poll() is None:
            status = peer.poll()
            now = status.get("sim_time_s") if status else now
            while now is not None and nudges and nudges[0][0] <= now:
                _, axis, sign = nudges.pop(0)
                peer.send("NUDGE", axis, sign, "fast")
            if not nudges and not mode_sent and now is not None and now >= plan["station_at_s"] - AIM_SETTLE_S:
                peer.send("MODE", "TRACKER")
                mode_sent = True
                print(f"aimed (pan {status.get('pan_deg'):.2f}, tilt {status.get('tilt_deg'):.2f} deg); "
                      "tracker authority", flush=True)
            if time.monotonic() >= next_ping:   # OP1 heartbeat until the station's console takes over
                peer.send("PING")
                next_ping = time.monotonic() + 0.1
            if station is None and mode_sent and now is not None and now >= plan["station_at_s"]:
                station = subprocess.Popen(
                    [sys.executable, "scripts/run_operator_station.py", "--headless-seconds", f"{STATION_SECONDS:g}",
                     "--output", str(station_dir), "--config", str(config), "--tower", tower.name],
                    cwd=ROOT, stdout=(output / "station.txt").open("w", encoding="utf-8"), stderr=subprocess.STDOUT)
                launched = time.monotonic()
                print(f"station started at sim {now:.2f} s", flush=True)
            if launched is not None and time.monotonic() - launched > 4.0:
                break
            time.sleep(0.005)
        peer.close()
        peer = None
        if station is None:
            raise SystemExit("the simulator ended before the station could start")
        station.wait()
        code = sim.wait(300)
        print(f"station exit {station.returncode}, simulator exit {code}", flush=True)
    finally:
        if peer is not None:
            peer.close()
        if station is not None and station.poll() is None:
            station.terminate()
            station.wait(30)
        if sim.poll() is None:
            sim.terminate()
            sim.wait(30)
        launcher_log.close()
    from eo_debug.analysis.pipeline import analyse, summary_text
    print(summary_text(analyse(run_dir, tower=tower.name)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
