#!/usr/bin/env python3
"""Unscored live RTP/OpenCV/EOM2 startup and restart check; no visual claim."""
from __future__ import annotations
import argparse
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'controllers'))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)
from eo_operator.protocol import OperatorRequest, encode, decode_status
from eo_runtime.host import ignore_udp_connreset, venv_python

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New ignored evidence directory.')
    parser.add_argument('--client-seconds', type=float, default=8)
    args = parser.parse_args()
    if not 2 <= args.client_seconds <= 30:
        parser.error('--client-seconds must be between 2 and 30')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    env = {k:v for k,v in os.environ.items() if k not in
           ('PYTHONPATH','PYTHONHOME','VIRTUAL_ENV','WEBOTS_HOME','SUMO_HOME') and not k.startswith('EO_')}
    py = venv_python(ROOT)
    processes = []
    summaries = []
    sender = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    ignore_udp_connreset(sender)
    sender.settimeout(.1)
    seq = time.monotonic_ns()
    def request(verb, *arguments):
        nonlocal seq
        seq += 1
        sender.sendto(encode(OperatorRequest(seq,verb,arguments)),('127.0.0.1',5800))
    try:
        with (output/'launcher.log').open('x', encoding="utf-8") as log:
            sim = subprocess.Popen([str(py),str(ROOT/'scripts/run_example.py'),'single_drone',
                '--headless','--quit','--duration',str(2*args.client_seconds+10),
                '--output',str(output/'run')],cwd=tempfile.gettempdir(),env=env,stdout=log,stderr=subprocess.STDOUT)
            processes.append(sim)
            deadline = time.monotonic()+60
            while time.monotonic()<deadline:
                request('PING')
                try: status = decode_status(sender.recv(8192))
                except socket.timeout: continue
                if status['sim_time_s'] >= 1: break
                if sim.poll() is not None: raise RuntimeError('Simulator exited before status')
                time.sleep(.05)
            else: raise RuntimeError('No live operator status before timeout')
            for run in range(2):
                with (output/f'tracker_{run}.log').open('x', encoding="utf-8") as tracker_log:
                    client = subprocess.Popen([str(py),str(ROOT/'scripts/run_example_tracker.py'),
                        '--headless-seconds',str(args.client_seconds),'--output',str(output/f'client_{run}')],
                        cwd=tempfile.gettempdir(),env=env,stdout=tracker_log,stderr=subprocess.STDOUT)
                    processes.append(client)
                    if client.wait(timeout=args.client_seconds+15):
                        raise RuntimeError(f'Tracker {run} failed; see its log')
                summaries.append(json.loads((output/f'client_{run}/measurement_summary.json').read_text(encoding="utf-8")))
            request('STOP')
            sim.wait(timeout=35)
            if sim.returncode: raise RuntimeError('Webots failed')
    finally:
        # Signal only children created here. Never stop a port/process-name owner.
        request('STOP')
        sender.close()
        for process in processes:
            if process.poll() is None:
                process.terminate()
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired: process.kill();process.wait()
    operator = json.loads((output/'run/operator/operator_summary.json').read_text(encoding="utf-8"))
    checks = {
        'both_clients_produce_measurements':all(s['measurements']>20 for s in summaries),
        'both_clients_produce_feedforward':all(s['feedforward_valid']>10 for s in summaries),
        'tower_accepts_measurements':operator['operator'].get('tracker_applied',0)>40,
        'no_projection_failures':operator['operator'].get('projection_unavailable',0)==0,
        'shutdown_invalidates':operator['operator'].get('tracking_invalid',0)>=2,
        'final_manual':operator['final']['mode']=='MANUAL',
        'final_wheels_stopped':operator['final']['wheel_rates_rad_s']==[0.,0.],
    }
    result = {'checks':checks,'clients':summaries,'operator':operator,
              'visual_acceptance':'pending','scored_acceptance_run':False,
              'scope':'central-box appearance only; no target identity claim'}
    (output/'summary.json').write_text(json.dumps(result,indent=2)+'\n', encoding="utf-8")
    print(json.dumps(checks,indent=2))
    return 0 if all(checks.values()) else 1

if __name__ == '__main__':
    raise SystemExit(main())
