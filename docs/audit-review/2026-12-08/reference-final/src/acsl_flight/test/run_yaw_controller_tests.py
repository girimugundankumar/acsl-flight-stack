#!/usr/bin/env python3
"""Compile/execute actual controller sources with logging disabled for tests.

Only target-header access specifiers become public in a temporary test copy.
Controller math, gains, filters, adaptive laws, allocation and trajectory code
are the production code. No ROS/PX4 or logging backend is exercised.
"""
import argparse
import shutil
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--boost-include', type=Path, help='Directory containing boost/ (optional if installed)')
p.add_argument('--sanitize', action='store_true')
p.add_argument('--only', default='', help='Substring of relative controller path')
p.add_argument('--core-only', action='store_true')
p.add_argument('--trajectory-mode', choices=['normal','lockstep'], default='normal')
a = p.parse_args()
pkg = Path(__file__).resolve().parents[1]
repo = pkg.parents[1]
inc = pkg/'include'
sources = sorted(s for s in (pkg/'src/control/platforms').rglob('*.cpp')
                 if 'bodyRateFeedforward(' in s.read_text() or 'forceToEuler(' in s.read_text())
assert len(sources) == 9, 'Expected five geometric MRAC and four Euler controllers'
flags = ['g++', '-std=c++17', '-O0', '-g0', '-Wno-deprecated-declarations', '-ffunction-sections', '-fdata-sections']
if a.sanitize:
    flags += ['-fsanitize=address,undefined', '-fno-omit-frame-pointer']
includes = [inc/'utils/eigen', inc/'utils/json/include']
includes += sorted({h.parent for h in inc.rglob('*.hpp')
                    if not any(v in h.relative_to(inc).parts for v in ('eigen', 'json'))})
if a.boost_include:
    includes.insert(0, a.boost_include.resolve())
with tempfile.TemporaryDirectory(prefix='acsl-yaw-controllers-') as td:
    tmp = Path(td)
    core = tmp/'math_tests'
    subprocess.run(flags + ['-I'+str(inc/'utils/eigen'), '-I'+str(inc/'utils/flightstack_helpers'),
                            str(pkg/'test/test_attitude_commands.cpp'), '-o', str(core)], check=True)
    subprocess.run([str(core)], check=True)
    adaptive = tmp/'adaptive_tests'
    subprocess.run(flags + ['-I'+str(inc/'utils/eigen'), '-I'+str(inc/'utils/adaptive_laws'),
                            str(pkg/'test/test_signed_adaptive_update.cpp'), '-o', str(adaptive)], check=True)
    subprocess.run([str(adaptive)], check=True)
    reference = tmp/'reference_tests'
    subprocess.run(flags + ['-I'+str(inc/'utils/eigen'), '-I'+str(inc/'utils/flightstack_helpers'),
                            '-I'+str(inc/'utils/json/include'), str(pkg/'test/test_attitude_reference_mrac.cpp'), '-o', str(reference)], check=True)
    subprocess.run([str(reference)], check=True)
    if a.core_only:
        raise SystemExit(0)
    # Flight files deliberately leave uncertainty unset. Test assumptions live
    # only in this temporary runtime tree and never alter delivered gains.
    runtime=tmp/'runtime'
    shutil.copytree(pkg/'params',runtime/'src/acsl_flight/params')
    for path in (runtime/'src/acsl_flight/params').rglob('*.json'):
        settings=json.loads(path.read_text())
        if settings.get('rotational_design')=='direct_mrac_v1':
            settings['DIRECT_MRAC']['inertia_uncertainty']['entrywise_percent']=10.0
            path.write_text(json.dumps(settings))
    print('TEST ONLY: 10% entrywise inertia bound in temporary gain copies; flight files unchanged.',flush=True)
    # Only the logging base is substituted; actual controller/logger declarations remain.
    (tmp/'flight_log.hpp').write_text('#pragma once\nnamespace _flight_log_ { class blackbox {}; }\n')
    config = (inc/'config/global_config.hpp').read_text()
    config = re.sub(r'#define SIMULATION_LOCKSTEP [01]', '#define SIMULATION_LOCKSTEP '+str(int(a.trajectory_mode=='lockstep')), config)
    (tmp/'global_config.hpp').write_text(config)
    print('Test trajectory mode:', a.trajectory_mode, '(repository selection unchanged)', flush=True)
    args = flags + ['-I'+str(tmp)] + ['-I'+str(i) for i in includes]
    objects = []
    for src in (inc/'utils/lyapunov_solver/continuous_lyapunov_equation.cpp',
                pkg/('src/lockstep_trajectory/lockstep_trajectory.cpp' if a.trajectory_mode=='lockstep' else 'src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp')):
        obj = tmp/(src.stem+'.o')
        subprocess.run(args + ['-c',str(src),'-o',str(obj)],check=True)
        objects.append(str(obj))
    for src in sources:
        rel = src.relative_to(pkg)
        if a.only not in str(rel):
            continue
        header = inc/Path(str(rel).replace('src/','',1)).with_suffix('.hpp')
        text = header.read_text()
        namespaces = re.findall(r'^namespace\s+(\w+)\s*\{',text,re.M)
        class_name = re.search(r'class\s+(\w+)\s*:\s*public controller_base',text).group(1)
        logger_name = class_name+'_logger'
        logger_header = header.with_name(header.stem+'_logger.hpp').read_text()
        logger_arguments = re.search(r'\b'+logger_name+r'\((.*?)\);', logger_header, re.S).group(1)
        qualified = '::'.join(namespaces)
        relaxed = tmp/'test_access.hpp'
        relaxed.write_text(re.sub(r'\bprivate\s*:', 'public:', text))
        preamble = '#include "test_access.hpp"\n'
        preamble += ''.join('namespace '+n+' {\n' for n in namespaces)
        preamble += f'''{logger_name}::{logger_name}({logger_arguments}) {{}}
void {logger_name}::logInitHeaders() {{}}
bool {logger_name}::logInitLogging() {{ return true; }}
void {logger_name}::logLogData() {{}}
'''
        preamble += '}\n'*len(namespaces)
        preamble += f'#include "{src}"\n'
        preamble += f'using Controller = {qualified}::{class_name};\n'
        platform = namespaces[0]
        preamble += f'const Eigen::Matrix3d test_inertia = {platform}::inertia_matrix_q;\n'
        preamble += '#define GEOMETRIC '+str(int('bodyRateFeedforward(' in src.read_text()))+'\n'
        preamble += '#define QRBP '+str(int(platform=='_qrbp_'))+'\n'
        preamble += '#define NA_EBCI '+str(int('na_ebci' in class_name))+'\n'
        gain_path = re.search(r'read_params\("\./(.*?)"\)',src.read_text()).group(1)
        preamble += f'#define CONTROLLER_GAIN_PATH "{gain_path}"\n'
        preamble += '#define TWO_LAYER '+str(int('GEOMETRIC_2L' in str(rel)))+'\n'
        preamble += f'#define CONTROLLER_LABEL "{rel}"\n'
        preamble += f'#include "{pkg}/test/test_controller_yaw.cpp"\n'
        unit = tmp/'test_unit.cpp'; unit.write_text(preamble)
        binary = tmp/'controller_tests'
        print('Compiling actual controller:',rel,flush=True)
        subprocess.run(args + [str(unit)] + objects + ['-Wl,--gc-sections','-o',str(binary)],cwd=repo,check=True)
        subprocess.run([str(binary)],cwd=runtime,check=True)
