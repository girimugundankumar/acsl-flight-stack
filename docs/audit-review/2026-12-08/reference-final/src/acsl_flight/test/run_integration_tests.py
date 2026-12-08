#!/usr/bin/env python3
"""Exercise FS-006 integration or YAW-04 startup in actual controllers, with no-op logging.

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
p.add_argument('--suite', choices=['integration', 'initialization'], default='integration')
p.add_argument('--negative-initialization', action='store_true', help='Disable startup seeding; initialization regression must fail')
p.add_argument('--only', default='', help='Comma-separated substrings of relative controller paths')
p.add_argument('--negative-cache', action='store_true', help='Inject the old cached RHS; the regression must reject it')
p.add_argument('--trajectory-mode', choices=['normal','lockstep'], default='normal')
a = p.parse_args()
pkg = Path(__file__).resolve().parents[1]
repo = pkg.parents[1]
inc = pkg/'include'
sources = sorted(s for s in (pkg/'src/control/platforms').rglob('*.cpp')
                 if '::model(' in s.read_text())
assert len(sources) == 12, 'Expected twelve current controller implementations'
flags = ['g++', '-std=c++17', '-O0', '-g0', '-Wno-deprecated-declarations', '-ffunction-sections', '-fdata-sections']
if a.sanitize:
    flags += ['-fsanitize=undefined', '-fno-sanitize-recover=all', '-fno-omit-frame-pointer']
includes = [inc/'utils/eigen', inc/'utils/json/include']
includes += sorted({h.parent for h in inc.rglob('*.hpp')
                    if not any(v in h.relative_to(inc).parts for v in ('eigen', 'json'))})
if a.boost_include:
    includes.insert(0, a.boost_include.resolve())
with tempfile.TemporaryDirectory(prefix='acsl-yaw-controllers-') as td:
    tmp = Path(td)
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
        if not any(part in str(rel) for part in a.only.split(',')):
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
        production = src.read_text()
        if a.negative_initialization:
            production = production.replace('const bool initialize = startup_.beginRun();',
                                            'startup_.beginRun(); const bool initialize = false;')
            injected = tmp/'injected_controller.cpp'; injected.write_text(production)
            preamble += f'#include "{injected}"\n'
        elif a.negative_cache:
            begin = production.index('  // Inputs and sample time are held')
            end = production.index('  dy.fill(0.0);', begin)
            production = production[:begin] + production[end:]
            injected = tmp/'injected_controller.cpp'; injected.write_text(production)
            preamble += f'#include "{injected}"\n'
        else:
            preamble += f'#include "{src}"\n'
        preamble += f'using Controller = {qualified}::{class_name};\n'
        preamble += f'#define FIXED_FILTER_A {namespaces[0]}::A_filter_roll_ref\n'
        preamble += f'#define FILTER_C {namespaces[0]}::C_filter_roll_ref\n'
        preamble += f'#define FILTER_SECOND_B {namespaces[0]}::B_filter_roll_dot_ref\n'
        plain_nmpc = class_name == 'nmpc'
        direct = 'direct_mrac.advance(' in production
        hybrid = class_name == 'nmpc_hybrid'
        preamble += '#define LOCKSTEP_TEST '+str(int(a.trajectory_mode=='lockstep'))+'\n'
        preamble += '#define BACKSTEPPING '+str(int(class_name=='backstepping_geometric'))+'\n'
        preamble += '#define PLAIN_NMPC '+str(int(plain_nmpc))+'\n'
        preamble += '#define DIRECT '+str(int(direct))+'\n'
        preamble += '#define HYBRID '+str(int(hybrid))+'\n'
        preamble += '#define CASH_KARP '+str(int('rk54.do_step' in production))+'\n'
        preamble += '#define QUADM_PID '+str(int(class_name=='pid'))+'\n'
        preamble += '#define GEOMETRIC_FILTER '+str(int('compute_translational_control_rate()' in production))+'\n'
        preamble += f'#define CONTROLLER_LABEL "{rel}"\n'
        preamble += 'using State = decltype(std::declval<Controller>().y);\n'
        members = re.findall(r'assignElementsToMembers\((csm\.\w+), (?:state|y), index\)', production)
        members = list(dict.fromkeys(members))
        assert members
        preamble += 'State packed(Controller& c) { State s{}; int index=0;\n'
        for member in members:
            preamble += f'  _utilities_::assignElementsToDxdt(c.{member},s,index);\n'
        preamble += '  if(index!=s.size())throw std::runtime_error("test packing mismatch"); return s; }\n'
        preamble += 'void poison_cache(Controller& c) {\n'
        if not plain_nmpc:
            fields=re.findall(r'assignElementsToDxdt\((cim\.\w+), dy, index\)', production)
            for field in dict.fromkeys(fields):
                preamble += f'  c.{field}.setConstant(std::numeric_limits<double>::quiet_NaN());\n'
        preamble += '}\n'
        preamble += '#define HAS_XREF '+str(int('csm.x_tran_ref' in members))+'\n'
        rate = next((f for f in ('csm.omega_ref','csm.omega_rot_ref') if f in members), '')
        preamble += '#define HAS_RATE_REF '+str(int(bool(rate)))+'\n'
        if rate:
            preamble += '#define RATE_REF '+rate+'\n'
        # Independent constructor check: all matrix/scalar runtime fields.
        mh = header.with_name(header.stem+'_members.hpp').read_text()
        preamble += 'void check_constructor_storage(Controller& c) {\n'
        for st, obj in [('controller_internal_members','cim'), ('controller_integrated_state_members','csm')]:
            body = re.search(r'struct '+st+r'\s*\{(.*?)\};', mh, re.S).group(1)
            for typ, name in re.findall(r'^\s*([\w:<>, +]+?)\s+(\w+)\s*(?:=|\{)', body, re.M):
                typ = typ.strip()
                expr = None
                if typ.startswith('std::array'):
                    if re.search(r'Matrix|Vector|Mat\d|Vec\d', typ):
                        expr = f'std::all_of(c.{obj}.{name}.begin(),c.{obj}.{name}.end(),[](const auto& v){{return v.allFinite();}})'
                elif 'Matrix' in typ or re.fullmatch(r'(?:Eigen::)?(?:Vector\d+d|Mat\w+|Vec\w+)', typ):
                    expr = f'c.{obj}.{name}.allFinite()'
                elif typ == 'double':
                    expr = f'std::isfinite(c.{obj}.{name})'
                elif 'Quaternion' in typ:
                    expr = f'c.{obj}.{name}.coeffs().allFinite()'
                if expr:
                    preamble += f'  if(!({expr})) throw std::runtime_error("constructor storage: {obj}.{name}");\n'
        preamble += '}\n'
        preamble += f'#include "{pkg}/test/test_controller_{a.suite}.cpp"\n'
        unit = tmp/'test_unit.cpp'; unit.write_text(preamble)
        binary = tmp/'controller_tests'
        print('Compiling actual controller:',rel,flush=True)
        subprocess.run(args + [str(unit)] + objects + ['-Wl,--gc-sections','-o',str(binary)],cwd=repo,check=True)
        subprocess.run([str(binary)],cwd=runtime,check=True)
        if direct:
            gain_path=re.search(r'read_params\("\./(.*?)"\)', production).group(1)
            gain=runtime/gain_path
            settings=json.loads(gain.read_text());settings['rotational_design']='legacy'
            gain.write_text(json.dumps(settings))
            print('Repeating', a.suite, 'regression in legacy rotational mode:', rel, flush=True)
            subprocess.run([str(binary)],cwd=runtime,check=True)
            settings['rotational_design']='direct_mrac_v1';gain.write_text(json.dumps(settings))
