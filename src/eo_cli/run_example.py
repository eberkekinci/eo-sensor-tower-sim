#!/usr/bin/env python3
"""Launch an example with a compatible simulator and project-owned pacing."""
import argparse
import hashlib
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid
import yaml
from eo_cli.configure import ROOT
from eo_runtime import host
from eo_runtime.geometry import apply_tower_geometry
from eo_runtime.world_generation import generate_world
from eo_scenarios.paths import scenario_path
from eo_scenarios.moving_cars import apply_pedestrians, load_pedestrians

#: Windows: how long to keep copying piped simulator output after Webots exits.
LOG_DRAIN_TIMEOUT_S = 10.0

def require_free_ports():
    network=yaml.safe_load((ROOT/'config/network.yaml').read_text(encoding='utf-8'))['network']
    op=json.loads((ROOT/'config/operator.json').read_text(encoding='utf-8'))
    endpoints=[(op['bind_host'],op['port'])]
    command=network['inbound']['command_channel']
    endpoints.append((command['bind_host'],command['port']))
    from eo_runtime.preflight import require_free_endpoints
    require_free_endpoints(endpoints)

def load_traffic_settings(scenario: Path, world_source: Path, basic_step_ms: int) -> dict[str, int]:
    """Validate the SUMO settings against the fixed, contiguous model pool."""
    document = yaml.safe_load(scenario.read_text(encoding='utf-8'))
    raw = document.get('traffic') if isinstance(document, dict) else None
    if not isinstance(raw, dict):
        raise ValueError(f'{scenario}: traffic must be a mapping.')
    names = ('seed', 'step_ms', 'max_vehicles', 'traci_port')
    settings = {}
    for name in names:
        value = raw.get(name)
        if type(value) is not int or value < 1:
            raise ValueError(f'{scenario}: traffic.{name} must be a positive integer.')
        settings[name] = value
    if settings['step_ms'] % basic_step_ms:
        raise ValueError(f'{scenario}: traffic.step_ms must be a multiple of the {basic_step_ms} ms world step.')
    if settings['traci_port'] > 65535:
        raise ValueError(f'{scenario}: traffic.traci_port must be at most 65535.')
    world = world_source.read_text(encoding='utf-8')
    indices = [int(x) for x in re.findall(r'(?m)^DEF SUMO_VEHICLE(\d+) Solid \{', world)]
    if indices != list(range(len(indices))) or settings['max_vehicles'] > len(indices):
        raise ValueError(f'{world_source}: traffic pool must be contiguous and cover max_vehicles={settings["max_vehicles"]}.')
    return settings


def apply_traffic_settings(world: Path, settings: dict[str, int]) -> None:
    """Update required Webots PROTO fields in the temporary launch world."""
    source = world.read_text(encoding='utf-8')
    matches = list(re.finditer(r'(?ms)^SumoInterface \{\n.*?^\}', source))
    if len(matches) != 1:
        raise ValueError(f'{world}: expected one SumoInterface, found {len(matches)}.')
    match = matches[0]
    block = match.group()
    for field, value in (('seed', settings['seed']), ('step', settings['step_ms']),
                         ('maxVehicles', settings['max_vehicles']), ('port', settings['traci_port'])):
        block, count = re.subn(rf'(?m)^(  {field} )\d+$', rf'\g<1>{value}', block)
        if count != 1:
            raise ValueError(f'{world}: expected one SumoInterface.{field}, found {count}.')
    world.write_text(source[:match.start()] + block + source[match.end():], encoding='utf-8')


def wait_for_traffic_port(port: int, timeout_s: float = 5.0) -> bool:
    """Wait only for normal SUMO subprocess shutdown; never terminate a process."""
    deadline = time.monotonic() + timeout_s
    while True:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.settimeout(0.2)
            occupied = probe.connect_ex(('127.0.0.1', port)) == 0
        if not occupied:
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)


def check_sumo_runtime(webots_home: Path, port: int) -> dict[str, str]:
    """Validate the installed stock city network and SUMO runtime for traffic."""
    tools = host.find_sumo_tools()
    if tools is None:
        raise ValueError(f'moving_cars requires sumo and netconvert; {host.sumo_install_hint()}.')
    binary = tools[0].resolve()
    sumo_home = host.sumo_home_for(binary)
    if sumo_home is None:
        raise ValueError(f'Cannot derive SUMO_HOME from {binary}; expected {binary.parents[1] / "share/sumo"} '
                         f'or {binary.parents[1]} with bin/ and tools/traci.')
    network = webots_home / 'projects/vehicles/worlds/city_net'
    files = ('sumo.net.xml', 'sumo.rou.xml', 'sumo.sumocfg')
    if any(not (network / name).is_file() for name in files):
        raise ValueError(f'The selected system Webots installation lacks the stock city_net traffic files under {network}.')
    from eo_runtime.preflight import require_free_endpoints
    require_free_endpoints([('127.0.0.1', port)], socket.SOCK_STREAM)
    version = subprocess.run([str(binary), '--version'], check=True,
                             capture_output=True, text=True).stdout.splitlines()[0]
    return {
        'home': str(sumo_home),
        'executable': str(binary),
        'version': version,
        'city_network': str(network),
        'city_network_sha256': hashlib.sha256((network / 'sumo.net.xml').read_bytes()).hexdigest(),
        'city_routes_sha256': hashlib.sha256((network / 'sumo.rou.xml').read_bytes()).hexdigest(),
    }


def track_controller_settings_path(path: Path | None) -> str | None:
    """--track-controller-settings as the tower will read it.

    Relative paths are taken from the current directory, like any command-line
    path. A file inside the checkout is passed project-relative (as in
    tracking_control.json); one outside it is passed absolute.
    """
    if path is None:
        return None
    resolved = path.expanduser().resolve()
    if not resolved.is_file():
        raise ValueError(f'--track-controller-settings {path} is not a file.')
    try:
        return resolved.relative_to(ROOT.resolve()).as_posix()
    except ValueError:
        return str(resolved)

def wait_for_simulator(process: subprocess.Popen, stop_requested: list, grace_s: float = 15.0) -> int:
    """Wait for the owned simulator; on Windows, escalate a stop that hangs.

    POSIX keeps the reference behaviour: one SIGTERM to the session group, then
    an unbounded wait. Windows polls so Ctrl+C reaches the handler, and ends the
    whole process tree if Webots ignores CTRL_BREAK for ``grace_s`` seconds, so
    its controllers are not orphaned.
    """
    if not host.is_windows():
        return process.wait()
    while True:
        try:
            return process.wait(timeout=0.2)
        except subprocess.TimeoutExpired:
            if stop_requested and time.monotonic() - stop_requested[0] >= grace_s:
                host.force_process_tree_stop(process)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('example', help='example name matching worlds/NAME.wbt and config/scenarios/NAME.yaml (legacy config/NAME.yaml fallback)')
    p.add_argument('--timing-profile',choices=['baseline_25fps','camera_50fps'],default='baseline_25fps')
    p.add_argument('--duration',type=float,default=1800)
    p.add_argument('--headless',action='store_true',help='Suppress the main 3D view; all sensor cameras still render.')
    p.add_argument('--quit',action='store_true',help='Exit the owned Webots process at the duration, rather than pause.')
    p.add_argument('--truth',action='store_true',help='Write local Supervisor scenario poses to ground_truth.csv; not tracking-error reporting.')
    p.add_argument('--debug-tracking',action='store_true',help='Record truth plus the tower\'s tracking inputs, controller steps and frames for offline analysis (operator/tracking_debug/).')
    p.add_argument('--truth-stream',action='store_true',help='Debug only: also send scene truth on network.outbound.telemetry.scene_truth for the oracle tracker (implies --debug-tracking; the tower never receives it).')
    p.add_argument('--track-controller',metavar='MODULE:CLASS',help='Track controller class for this run (default: config/tracking_control.json); "pid" or an installed module:Class subclassing TrackController.')
    p.add_argument('--track-controller-settings',type=Path,metavar='JSON',help='Settings file for --track-controller (required when it names another class than the configured one).')
    p.add_argument('--unpaced',action='store_true',help='Run fast without wall pacing for capacity measurement.')
    p.add_argument('--output',type=Path,help='A new output directory; existing paths are refused.')
    a=p.parse_args()
    if a.truth_stream:a.debug_tracking=True
    try:
        if not math.isfinite(a.duration) or a.duration<=0:raise ValueError('duration must be finite and positive')
        from eo_runtime.preflight import check_run
        controller_settings = track_controller_settings_path(a.track_controller_settings)
        checked = check_run(ROOT, a.example, a.timing_profile, controller=a.track_controller,
                            controller_settings=controller_settings, truth_stream=a.truth_stream)
        local = checked['local']
        source_world, scenario_config = checked['source_world'], checked['scenario_config']
        traffic, pedestrians, sumo = checked['traffic'], checked['pedestrians'], checked['sumo']
        out=(a.output or ROOT/'outputs'/f'{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}_{a.example}_{uuid.uuid4().hex[:8]}').resolve()
        out.mkdir(parents=True,exist_ok=False)
    except (ValueError,OSError,RuntimeError,KeyError,TypeError,yaml.YAMLError,subprocess.SubprocessError) as error:p.exit(2,"Run preflight failed: "+str(error)+'\n')
    if a.timing_profile=='camera_50fps':print('EXPERIMENTAL 50 fps: known issue HIGH-RATE-001; see docs/known_issues.md.',flush=True)
    env={k:v for k,v in os.environ.items() if k not in ('WEBOTS_HOME','SUMO_HOME') and not k.startswith(('EO_','WEBOTS_HOME_'))}
    env.update({'EO_SCENE_RESULTS_DIR':str(out),'EO_NETWORK_DURATION_S':str(a.duration),
                'EO_MANUAL_DURATION_S':str(a.duration),'EO_SCENE_DURATION_S':str(a.duration),
                'EO_SCENE_QUIT_ON_COMPLETE':'1' if a.quit else '0',
                'EO_SCENE_TRUTH':'1' if a.truth or a.debug_tracking else '0',
                'EO_TRACKING_DEBUG':'1' if a.debug_tracking else '0',
                'EO_SCENE_TRUTH_STREAM':'1' if a.truth_stream else '0','EO_VALIDATION_RUN':'1' if a.headless else '0',
                'EO_SCENE_PACED':'0' if a.unpaced else '1'})
    if a.track_controller is not None or controller_settings is not None:
        from eo_tracking.config import CONTROLLER_CLASS_ENV, CONTROLLER_SETTINGS_ENV
        env[CONTROLLER_CLASS_ENV] = checked['track_controller']['class']
        env[CONTROLLER_SETTINGS_ENV] = checked['track_controller']['settings']
    env['WEBOTS_HOME'] = local['webots_home']
    if sumo is not None:
        env['SUMO_HOME'] = sumo['home']
    handle,name=tempfile.mkstemp(prefix='.'+a.example+'.',suffix='.wbt',dir=ROOT/'worlds')
    os.close(handle);world=Path(name)
    try:
        generate_world(source_world,world,a.timing_profile)
        # Configuration owns the tower structure: the world runs what is published.
        apply_tower_geometry(world, ROOT)
        if traffic is not None:
            apply_traffic_settings(world, traffic)
            apply_pedestrians(world, pedestrians)
        # The executable verified by configure: PATH webots on Linux, the
        # absolute webots.exe on Windows (the installer does not set PATH).
        command=[local['webots_command'],'--mode=fast','--stdout','--stderr']
        if a.headless:command+=['--batch','--no-rendering']
        command.append(str(world))
        identity={'example':a.example,'timing_profile':a.timing_profile,
            'paced':not a.unpaced,
            'truth':a.truth or a.debug_tracking,'debug_tracking':a.debug_tracking,
            'truth_stream':checked['scene_truth'] or False,
            'duration_s':a.duration,
            'track_controller':{**checked['track_controller'],
                                'source':('command line' if a.track_controller is not None
                                          or controller_settings is not None
                                          else 'config/tracking_control.json')},
            'webots_command':local['webots_command'],
            'webots_resolved_executable':str(Path(local['webots_command']).resolve()),
            'webots_commit':local['commit'],
            'webots_release_family':local['release_family'],
            'webots_version':local['version'],
            'webots_compatibility':local['compatibility'],'command':command}
        if sumo is not None:
            identity['sumo'] = {**sumo, 'settings': traffic}
            identity['pedestrians'] = pedestrians
        (out/'run.json').write_text(json.dumps(identity,indent=2)+'\n',encoding='utf-8')
        print(f'Outputs: {out}\nConsole: {host.venv_python_hint()} scripts/manual_console.py',flush=True)
        with (out/'webots.log').open('wb') as log:
            # Windows webots.exe writes nothing to a file handle; copy its pipe instead.
            piped=host.simulator_output_needs_pipe()
            process=subprocess.Popen(command,cwd=ROOT,env=env,stdout=subprocess.PIPE if piped else log,
                                     stderr=subprocess.STDOUT,**host.process_group_popen_kwargs())
            copier=host.copy_pipe_to_file(process.stdout,log) if piped else None
            stop_requested=[]
            def stop(signum,frame):
                if not stop_requested:stop_requested.append(time.monotonic())
                host.request_process_group_stop(process)
            previous={sig:signal.signal(sig,stop) for sig in (signal.SIGINT,signal.SIGTERM)}
            try:code=wait_for_simulator(process,stop_requested)
            finally:
                for sig,handler in previous.items():signal.signal(sig,handler)
                if copier is not None:
                    copier.join(timeout=LOG_DRAIN_TIMEOUT_S)
                    if copier.is_alive():
                        print(f'Simulator output stayed open {LOG_DRAIN_TIMEOUT_S:g} s after Webots exited; '
                              f'{out}/webots.log may be incomplete. Check for a straggling controller.',
                              file=sys.stderr)
        if sumo is not None and not wait_for_traffic_port(traffic['traci_port']):
            print(f'SUMO TraCI port {traffic["traci_port"]} remained occupied after Webots exit; '
                  'inspect its owner before another launch.', file=sys.stderr)
        if code:print(f'Webots exited {code}; inspect {out}/webots.log',file=sys.stderr)
        return code
    finally:
        for path in (world, world.with_name('.'+world.stem+'.wbproj')):
            try:path.unlink(missing_ok=True)
            except PermissionError:
                # Windows refuses while a straggling process still holds it.
                print(f'Could not remove temporary {path}; delete it once Webots has exited.',file=sys.stderr)

if __name__=='__main__':raise SystemExit(main())
