#!/usr/bin/env python3
"""Check direct-MRAC flight gains without ROS or aircraft connection.

Uses the production C++ configuration check and compiled platform inertia.
Default: all five delivered geometric gain files. An unset bound fails.
Select a vehicle with --platform, or one file with --platform and --gains.
No gain files are changed. Return status is nonzero if any selected check fails.
"""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--boost-include',type=Path)
p.add_argument('--platform',choices=['quadm','qrbp','x8'])
p.add_argument('--gains',type=Path,help='One explicit gain file; requires --platform')
p.add_argument('--config-root',type=Path,help='Alternative repository-style configuration root')
a=p.parse_args()
if a.gains and not a.platform:p.error('--gains requires --platform')
pkg=Path(__file__).resolve().parents[1];inc=pkg/'include';repo=pkg.parents[1]
config_root=a.config_root.resolve() if a.config_root else repo
targets=[]
if a.gains:targets=[(a.platform,a.gains.resolve())]
else:
 for platform,controller in [('quadm','MRAC_GEOMETRIC'),('quadm','MRAC_GEOMETRIC_2L'),
                             ('quadm','MRAC_GEOMETRIC_NA_EBCI'),('qrbp','MRAC_GEOMETRIC'),('x8','MRAC_GEOMETRIC')]:
  if not a.platform or platform==a.platform:
   targets.append((platform,config_root/f'src/acsl_flight/params/control_algorithms/{platform}/{controller}/gains_{controller}.json'))
with tempfile.TemporaryDirectory(prefix='direct-mrac-preflight-') as td:
 binary=Path(td)/'preflight'
 includes=[inc/'utils/eigen',inc/'utils/json/include',inc/'utils/flightstack_helpers',inc/'utils/lyapunov_solver']
 includes += [inc/'control/platforms'/v for v in ['quadm','qrbp','x8']]
 if a.boost_include:includes.insert(0,a.boost_include.resolve())
 subprocess.run(['g++','-std=c++17','-O1','-g0','-Wno-deprecated-declarations']+['-I'+str(v) for v in includes]+
                [str(pkg/'test/preflight_direct_mrac.cpp'),'-o',str(binary)],check=True)
 reports=[]
 for platform,path in targets:
  result=subprocess.run([str(binary),platform,str(path)],capture_output=True,text=True)
  if result.returncode not in (0,1):raise RuntimeError(result.stderr)
  reports.append(json.loads(result.stdout))
 print(json.dumps({'passed':all(r['passed'] for r in reports),'checks':reports},indent=2))
 raise SystemExit(0 if all(r['passed'] for r in reports) else 1)
