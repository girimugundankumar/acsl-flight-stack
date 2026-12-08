#!/usr/bin/env python3
"""Build the source at the reviewed PR revision and run command-generator checks."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

PORT = 'f9e3fabe5387dbd4899353934097ec25c736a286'
HERE = Path(__file__).resolve().parent
PACKAGE = Path('src/acsl_flight')
GAINS = Path('params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json')


def run(args, **kwargs):
    return subprocess.run(args, check=True, text=True, **kwargs)


def verify_checkout(root):
    head = run(['git', '-C', root, 'rev-parse', 'HEAD'], capture_output=True).stdout.strip()
    if head != PORT:
        raise SystemExit(f'Expected {PORT}, received {head}')
    run(['git', '-C', root, 'diff', '--quiet', 'HEAD', '--', str(PACKAGE)])
    for subdir in ('eigen', 'json'):
        dependency = root / PACKAGE / 'include/utils' / subdir
        rel = dependency.relative_to(root)
        pin = run(['git', '-C', root, 'rev-parse', f'HEAD:{rel}'], capture_output=True).stdout.strip()
        # Git archives may provide dependency files without their own repository.
        if (dependency / '.git').exists():
            seen = run(['git', '-C', dependency, 'rev-parse', 'HEAD'], capture_output=True).stdout.strip()
            if seen != pin:
                raise SystemExit(f'Unexpected dependency revision for {rel}')
            run(['git', '-C', dependency, 'diff', '--quiet', 'HEAD'])


def build(root, prefix, out, jobs):
    package = root / PACKAGE
    cmake = (package / 'CMakeLists.txt').read_text()
    includes = re.findall(r'\$\{CMAKE_CURRENT_SOURCE_DIR\}/(include/[^\s)]+)', cmake)
    flags = ['g++', '-std=c++17', '-O0', '-g0', '-DBOOST_LOG_DYN_LINK', '-pthread',
             '-Wno-deprecated-declarations', '-DSELECTED_PLATFORM=__QUADM__',
             '-DSELECTED_CONTROLLER=__BACKSTEPPING_GEOMETRIC__']
    if prefix:
        flags += ['-I' + str(prefix / 'include')]
    flags += ['-I' + str(package / path) for path in dict.fromkeys(includes) if (package / path).is_dir()]
    control = package / 'src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC'
    sources = [control / 'BACKSTEPPING_GEOMETRIC_TD.cpp', control / 'BACKSTEPPING_GEOMETRIC_TD_logger.cpp',
               package / 'include/utils/lyapunov_solver/continuous_lyapunov_equation.cpp',
               package / 'src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp',
               HERE / 'command_filters.cpp']
    objects = [out / (src.stem + '.o') for src in sources]
    def compile_one(pair):
        src, obj = pair
        run(flags + ['-c', src, '-o', obj])
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        list(pool.map(compile_one, zip(sources, objects)))
    link = ['-L' + str(prefix / 'lib'), '-Wl,-rpath,' + str(prefix / 'lib')] if prefix else []
    run(flags + objects + link + ['-lboost_log_setup', '-lboost_log', '-lboost_thread', '-lboost_filesystem',
                                  '-o', out / 'checks'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkout', type=Path)
    parser.add_argument('--boost-prefix', type=Path)
    parser.add_argument('--jobs', type=int, default=1)
    args = parser.parse_args()
    root = args.checkout.resolve()
    verify_checkout(root)
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        build(root, args.boost_prefix.resolve() if args.boost_prefix else None, work, args.jobs)
        for mode in ('constrained', 'unconstrained'):
            case = work / mode
            for path in (Path('params/flight_params/flight_main_params.json'), GAINS):
                dst = case / PACKAGE / path
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(root / PACKAGE / path, dst)
            gains = case / PACKAGE / GAINS
            profile = json.loads(gains.read_text())
            profile['BACKSTEPPING']['use_constraint'] = mode == 'constrained'
            gains.write_text(json.dumps(profile))
            run([work / 'checks', mode], cwd=case)


if __name__ == '__main__':
    main()
