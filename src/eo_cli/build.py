#!/usr/bin/env python3
"""Build and test the native RTP library and frame-level bridge."""
import argparse
from pathlib import Path
import subprocess
from eo_runtime.preflight import check_build_tools
from eo_runtime.paths import project_root
ROOT = project_root()
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--jobs',type=int,default=4);a=p.parse_args()
    if a.jobs<1:p.error('--jobs must be positive')
    try: check_build_tools()
    except (ValueError, OSError, subprocess.SubprocessError) as error: p.exit(2, f"Build preflight failed: {error}\n")
    for source,destination in [('external/udp_rtp','build/udp_rtp'),('native/eo_net_bridge','build/eo_net_bridge')]:
        subprocess.run(['cmake','-S',source,'-B',destination,'-DCMAKE_BUILD_TYPE=Release'],cwd=ROOT,check=True)
        subprocess.run(['cmake','--build',destination,'--parallel',str(a.jobs)],cwd=ROOT,check=True)
        subprocess.run(['ctest','--test-dir',destination,'--output-on-failure'],cwd=ROOT,check=True)
if __name__=='__main__':main()
