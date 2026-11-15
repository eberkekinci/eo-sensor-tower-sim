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
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid
import yaml
from eo_cli.configure import ROOT
from eo_runtime.world_generation import generate_world
from eo_scenarios.paths import scenario_path
from eo_scenarios.moving_cars import apply_pedestrians, load_pedestrians

def require_free_ports():
    network=yaml.safe_load((ROOT/'config/network.yaml').read_text())['network']
    op=json.loads((ROOT/'config/operator.json').read_text())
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
    executable = shutil.which('sumo')
    netconvert = shutil.which('netconvert')
    if executable is None or netconvert is None:
        raise ValueError('moving_cars requires sumo and netconvert; on Ubuntu run sudo apt install sumo sumo-tools.')
    binary = Path(executable).resolve()
    sumo_home = binary.parents[1] / 'share/sumo'
    if not (sumo_home / 'bin/sumo').is_file() or not (sumo_home / 'tools/traci').is_dir():
        raise ValueError(f'Cannot derive SUMO_HOME from {binary}; expected {sumo_home}/bin and tools/traci.')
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


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('example', help='example name matching worlds/NAME.wbt and config/scenarios/NAME.yaml (legacy config/NAME.yaml fallback)')
    p.add_argument('--timing-profile',choices=['baseline_25fps','camera_50fps'],default='baseline_25fps')
    p.add_argument('--tracker-input', choices=['measurements', 'rates'],
                   help='Override config/tracking_control.json for this run.')
    p.add_argument('--duration',type=float,default=1800)
    p.add_argument('--headless',action='store_true',help='Suppress the main 3D view; all sensor cameras still render.')
    p.add_argument('--quit',action='store_true',help='Exit the owned Webots process at the duration, rather than pause.')
    p.add_argument('--truth',action='store_true',help='Write local Supervisor scenario poses to ground_truth.csv; not tracking-error reporting.')
    p.add_argument('--unpaced',action='store_true',help='Run fast without wall pacing for capacity measurement.')
    p.add_argument('--output',type=Path,help='A new output directory; existing paths are refused.')
    a=p.parse_args()
    try:
        if not math.isfinite(a.duration) or a.duration<=0:raise ValueError('duration must be finite and positive')
        from eo_runtime.preflight import check_run
        checked = check_run(ROOT, a.example, a.timing_profile)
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
                'EO_SCENE_TRUTH':'1' if a.truth else '0','EO_VALIDATION_RUN':'1' if a.headless else '0',
                'EO_SCENE_PACED':'0' if a.unpaced else '1'})
    env['WEBOTS_HOME'] = local['webots_home']
    if sumo is not None:
        env['SUMO_HOME'] = sumo['home']
    if a.tracker_input:
        env['EO_SCENE_INPUT_MODE'] = a.tracker_input
    handle,name=tempfile.mkstemp(prefix='.'+a.example+'.',suffix='.wbt',dir=ROOT/'worlds')
    os.close(handle);world=Path(name)
    try:
        generate_world(source_world,world,a.timing_profile)
        if traffic is not None:
            apply_traffic_settings(world, traffic)
            apply_pedestrians(world, pedestrians)
        command=['webots','--mode=fast','--stdout','--stderr']
        if a.headless:command+=['--batch','--no-rendering']
        command.append(str(world))
        identity={'example':a.example,'timing_profile':a.timing_profile,
            'paced':not a.unpaced,
            'tracker_input':a.tracker_input or 'configuration default',
            'duration_s':a.duration,'webots_command':local['webots_command'],
            'webots_resolved_executable':str(Path(local['webots_command']).resolve()),
            'webots_commit':local['commit'],
            'webots_release_family':local['release_family'],
            'webots_version':local['version'],
            'webots_compatibility':local['compatibility'],'command':command}
        if sumo is not None:
            identity['sumo'] = {**sumo, 'settings': traffic}
            identity['pedestrians'] = pedestrians
        (out/'run.json').write_text(json.dumps(identity,indent=2)+'\n')
        print(f'Outputs: {out}\nConsole: .venv/bin/python scripts/manual_console.py',flush=True)
        with (out/'webots.log').open('w') as log:
            process=subprocess.Popen(command,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            def stop(signum,frame):
                if process.poll() is None:os.killpg(process.pid,signal.SIGTERM)
            previous={sig:signal.signal(sig,stop) for sig in (signal.SIGINT,signal.SIGTERM)}
            try:code=process.wait()
            finally:
                for sig,handler in previous.items():signal.signal(sig,handler)
        if sumo is not None and not wait_for_traffic_port(traffic['traci_port']):
            print(f'SUMO TraCI port {traffic["traci_port"]} remained occupied after Webots exit; '
                  'inspect its owner before another launch.', file=sys.stderr)
        if code:print(f'Webots exited {code}; inspect {out}/webots.log',file=sys.stderr)
        return code
    finally:
        world.unlink(missing_ok=True)
        world.with_name('.'+world.stem+'.wbproj').unlink(missing_ok=True)

if __name__=='__main__':raise SystemExit(main())
