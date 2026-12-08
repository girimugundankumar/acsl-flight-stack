#!/usr/bin/env python3
"""Exercise QRBP MRAC_PID with shipped and temporary diagnostic gain profiles."""

import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, help='Checkout to test (default: this checkout)')
    parser.add_argument('--dependency-repo', type=Path,
                        help='Optional checkout supplying the same pinned Eigen/JSON submodules')
    parser.add_argument('--boost-include', type=Path, help='Directory containing boost/')
    parser.add_argument('--sanitize', action='store_true', help='Enable undefined-behavior sanitizer')
    args = parser.parse_args()
    repo = (args.repo or Path(subprocess.check_output(
        ['git', '-C', str(Path(__file__).resolve().parent), 'rev-parse', '--show-toplevel'], text=True).strip())).resolve()
    pkg = repo / 'src/acsl_flight'
    inc = pkg / 'include'
    dependency_repo = (args.dependency_repo or repo).resolve()
    dependency_inc = dependency_repo / 'src/acsl_flight/include'
    dependencies = ['src/acsl_flight/include/utils/eigen', 'src/acsl_flight/include/utils/json']
    for dependency in dependencies:
        expected = subprocess.check_output(['git', '-C', str(repo), 'rev-parse', 'HEAD:' + dependency], text=True).strip()
        actual = subprocess.check_output(['git', '-C', str(dependency_repo / dependency), 'rev-parse', 'HEAD'], text=True).strip()
        if expected != actual:
            parser.error(f'{dependency}: expected {expected}, found {actual}; initialize the pinned submodule')
        print(f'Dependency {dependency}: {actual}', flush=True)
    controller_rel = Path('control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID')
    header = (inc / controller_rel).with_suffix('.hpp')
    source = (pkg / 'src' / controller_rel).with_suffix('.cpp')
    test = Path(__file__).resolve().with_name('test_mrac_pid_adaptation.cpp')
    includes = [dependency_inc / 'utils/eigen', dependency_inc / 'utils/json/include']
    includes += sorted({p.parent for p in inc.rglob('*.hpp')
                        if not any(x in p.relative_to(inc).parts for x in ('eigen', 'json'))})
    if args.boost_include:
        includes.insert(0, args.boost_include.resolve())
    flags = ['g++', '-std=c++17', '-O0', '-g0', '-Wno-deprecated-declarations',
             '-ffunction-sections', '-fdata-sections']
    if args.sanitize:
        flags += ['-fsanitize=undefined', '-fno-sanitize-recover=all', '-fno-omit-frame-pointer']
    print(subprocess.check_output(['g++', '--version'], text=True).splitlines()[0], flush=True)
    print('Testing actual QRBP MRAC_PID; UBSan:', args.sanitize, flush=True)
    with tempfile.TemporaryDirectory(prefix='acsl-fs039-') as directory:
        tmp = Path(directory)
        # Preserve the original include guard so the production .cpp reuses
        # this declaration; no method body is extracted or reimplemented.
        (tmp / 'test_access.hpp').write_text(re.sub(r'\bprivate\s*:', 'public:', header.read_text()))
        (tmp / 'flight_log.hpp').write_text('#pragma once\nnamespace _flight_log_ { class blackbox {}; }\n')
        unit = tmp / 'test_unit.cpp'
        unit.write_text(f'''#include "test_access.hpp"
namespace _qrbp_ {{ namespace _mrac_pid_ {{
mrac_pid_logger::mrac_pid_logger(controller_internal_members*, controller_integrated_state_members*,
                               Eigen::Vector<float, 8>*, const std::string&) {{}}
void mrac_pid_logger::logInitHeaders() {{}}
bool mrac_pid_logger::logInitLogging() {{ return true; }}
void mrac_pid_logger::logLogData() {{}}
}} }}
#include "{source.as_posix()}"
using Controller = _qrbp_::_mrac_pid_::mrac_pid;
#include "{test.as_posix()}"
''')
        command = flags + ['-I' + str(tmp)] + ['-I' + str(p) for p in includes]
        objects = []
        for implementation in (inc / 'utils/lyapunov_solver/continuous_lyapunov_equation.cpp',
                               pkg / 'src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp'):
            obj = tmp / (implementation.stem + '.o')
            subprocess.run(command + ['-c', str(implementation), '-o', str(obj)], check=True, cwd=repo)
            objects.append(str(obj))
        binary = tmp / 'fs039_test'
        subprocess.run(command + [str(unit)] + objects + ['-Wl,--gc-sections', '-o', str(binary)],
                       check=True, cwd=repo)
        profile = pkg / 'params/control_algorithms/qrbp/MRAC_PID/gains_MRAC_PID.json'
        gains = json.loads(profile.read_text())
        # A synthetic positive control for excitation, never a deployment profile.
        for section in gains.values():
            for key, block in section.items():
                if key.startswith('Gamma_'):
                    block['scaling_coef'] = 0.01
        fixture = tmp / 'diagnostic.json'
        fixture.write_text(json.dumps(gains))
        return subprocess.run([str(binary), str(fixture)], cwd=repo).returncode


if __name__ == '__main__':
    raise SystemExit(main())
