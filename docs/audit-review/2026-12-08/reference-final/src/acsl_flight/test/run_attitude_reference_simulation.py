#!/usr/bin/env python3
"""Build and run twelve direct-MRAC rotational-only scenarios; emit CSV to stdout."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--sanitize',action='store_true')
a=p.parse_args();pkg=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix='attitude-reference-sim-') as td:
 binary=Path(td)/'simulation'
 args=['g++','-std=c++17','-O1' if a.sanitize else '-O2','-g0']
 if a.sanitize:args+=['-fsanitize=address,undefined','-fno-omit-frame-pointer']
 args+=['-I'+str(pkg/'include/utils/eigen'),'-I'+str(pkg/'include/utils/flightstack_helpers'),str(pkg/'test/simulate_attitude_reference.cpp'),'-o',str(binary)]
 subprocess.run(args,check=True)
 subprocess.run([str(binary)],check=True,env=os.environ.copy())
