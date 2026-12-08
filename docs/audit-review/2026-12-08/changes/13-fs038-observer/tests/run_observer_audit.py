#!/usr/bin/env python3
"""Compare independent QRBP MRAC_OBSERVER runs and verify their production logs."""

import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile


def git(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args], text=True).strip()


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def max_delta(left, right):
    check(len(left) == len(right) and len(left) > 0, "Incompatible channels")
    check(all(math.isfinite(v) for v in [*left, *right]), "Nonfinite trace")
    return max(abs(a - b) for a, b in zip(left, right))


def compile_fixture(repo, dependency_repo, boost, temporary):
    pkg = repo / "src/acsl_flight"
    inc = pkg / "include"
    includes = []
    for name, subdir in (("eigen", ""), ("json", "include")):
        path = Path("src/acsl_flight/include/utils") / name
        revision = git(repo, "rev-parse", f"HEAD:{path.as_posix()}")
        check(git(dependency_repo / path, "rev-parse", "HEAD") == revision,
              f"Initialize the pinned {name} submodule")
        includes.append(dependency_repo / path / subdir)
        print(f"{name}: {revision}", flush=True)
    includes += sorted({h.parent for h in inc.rglob("*.hpp")
                        if not {"eigen", "json"}.intersection(h.relative_to(inc).parts)})
    link_flags = []
    if boost:
        includes.insert(0, boost / "include")
        link_flags = ["-L" + str(boost / "lib"), "-Wl,-rpath," + str(boost / "lib")]
    flags = ["g++", "-std=c++17", "-O0", "-g0", "-Wno-deprecated-declarations",
             "-DBOOST_LOG_DYN_LINK", "-pthread"] + ["-I" + str(p) for p in includes]
    sources = pkg / "src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER"
    fixture = Path(__file__).resolve().with_name("observer_trace.cpp")
    objects = []
    for source in (sources / "MRAC_OBSERVER.cpp", sources / "MRAC_OBSERVER_logger.cpp",
                   inc / "utils/lyapunov_solver/continuous_lyapunov_equation.cpp",
                   pkg / "src/piecewise_polynomial_trajectory/piecewise_polynomial_trajectory.cpp", fixture):
        obj = temporary / (source.stem + ".o")
        # Only the fixture needs private access to perturb/observe the packed state.
        access = ["-fno-access-control"] if source == fixture else []
        subprocess.run(flags + access + ["-c", source, "-o", obj], check=True)
        objects.append(obj)
    executable = temporary / "observer_test"
    subprocess.run(["g++", *objects, *link_flags, "-lboost_log_setup", "-lboost_log",
                    "-lboost_thread", "-lboost_filesystem", "-pthread", "-o", executable], check=True)
    return executable


GAIN_BLOCKS = (("K_hat_y_mrao", 3, 3), ("K_hat_y_2l_mrao", 3, 3),
               ("Theta_hat_mrao", 4, 3), ("Theta_hat_2l_mrao", 4, 3), ("K_hat_g_y_2l_mrao", 3, 3))
FLAG_ORDER = ("K_hat_y_mrao", "Theta_hat_mrao", "K_hat_y_2l_mrao", "Theta_hat_2l_mrao", "K_hat_g_y_2l_mrao")


def check_logger(folder, ticks):
    with (folder / "MRAC_OBSERVER/controller_log.log").open() as stream:
        header, *records = csv.reader(stream, skipinitialspace=True)
    check(len(records) == len(ticks), "Production log row count")
    gain_columns = [f"{name} index-({i}|{j}) [-]" for name, rows, cols in GAIN_BLOCKS
                    for j in range(cols) for i in range(rows)]
    for row, tick in zip(records, ticks):
        check(len(row) == len(header), "Production log header/data alignment")
        fields = dict(zip(header, row))
        for key, label in (("mrao", "MRAO"), ("two_layer", "2L MRAO")):
            columns = [f"Estimated Position {label} {axis} [m]" for axis in ("x", "y", "z", "vx", "vy", "vz")]
            compare_log(fields, columns, tick[key])
        compare_log(fields, gain_columns, tick["gains"])
        compare_log(fields, ["proj_op_activated_" + name for name in FLAG_ORDER], tick["projection"])


def compare_log(row, columns, values):
    for column, value in zip(columns, values):
        # The production stream writes six significant digits by default.
        check(math.isclose(float(row[column]), value, rel_tol=6e-6, abs_tol=1e-12),
              f"Production log differs from sampled state at {column}")


def compare(runs):
    base = runs["baseline"]["ticks"]
    controls = ("force", "torque", "thrust", "motors")
    print("Max absolute component changes from baseline after the common warm-up")
    print("case       | own derivative (position rate, velocity rate) | force [N] | torque [N m] | thrust [N] | motor")
    for case, other in (("mrao", "two_layer"), ("two_layer", "mrao")):
        ticks = runs[case]["ticks"]
        check(ticks[0] == base[0], "Warm-up mismatch")
        for index, (a, b) in enumerate(zip(base[1:], ticks[1:]), 1):
            for field in (*controls, "measured", "reference", "next_control_state", other, other + "_dot",
                          "next_" + other, other + "_gain_dot"):
                check(max_delta(a[field], b[field]) == 0, f"{case}, tick {index}, unexpected change to {field}")
            check(max_delta(a[case], b[case]) > 0, f"{case}: perturbation lost")
            check(max_delta(a[case + "_dot"], b[case + "_dot"]) > 0, f"{case}: inactive observer derivative")
            check(max_delta(a["next_" + case], b["next_" + case]) > 0, f"{case}: equal next estimates")
        check(max_delta(ticks[1][case + "_gain_dot"], base[1][case + "_gain_dot"]) > 0,
              f"{case}: perturbation did not reach adaptive gain law")
        if case == "two_layer":
            check(max_delta(ticks[1]["transient_gain_dot"], base[1]["transient_gain_dot"]) > 0,
                  "Two-layer transient gain law did not respond")
        rate_deltas = [max(max_delta(a[case + "_dot"][s], b[case + "_dot"][s])
                           for a, b in zip(base[1:], ticks[1:])) for s in (slice(0, 3), slice(3, 6))]
        print(f"{case:10} | {rate_deltas[0]:.8g} m/s, {rate_deltas[1]:.8g} m/s^2 | 0 | 0 | 0 | 0")

    # This positive control perturbs the input on the feedback path.
    changed = runs["measurement"]["ticks"]
    check(changed[0] == base[0], "Measurement warm-up mismatch")
    deltas = [max(max_delta(a[field], b[field]) for a, b in zip(base[1:], changed[1:])) for field in controls]
    check(all(d > 0 for d in deltas), "Measured-position intervention did not change every command group")
    check(all(a["reference"] == b["reference"] for a, b in zip(base, changed)), "Reference changed")
    print("measurement| 0.03 m measured x step | " + " | ".join(f"{v:.8g}" for v in deltas))
    for case, run in runs.items():
        ticks = run["ticks"]
        for key in ("mrao", "two_layer"):
            for i in range(len(ticks) - 1):
                # The only external intervention into this block occurs before tick 1.
                if i == 0 and case == key:
                    continue
                check(max_delta(ticks[i]["next_" + key], ticks[i+1][key]) == 0, "Next update did not unpack estimate")
            check(max_delta(ticks[0][key], ticks[0]["next_" + key]) > 0, f"{key} never advanced at startup")
    print("PASS: constructor gains, first-update seeding, packed derivatives/increments and next-tick unpacking")
    print("PASS: production logs match 12 estimate components, 51 gain entries and five flags for all 20 rows")
    max_residual = max(run["max_scaled_frozen_residual"] for run in runs.values())
    print(f"Max scaled difference from a frozen-RHS increment (FS-006): {max_residual:.3g}")
    print("Seed squared Frobenius norms (Ky, Kg):", runs["baseline"]["seed_norms_squared"])
    print("Configured squared outer radii (Ky, Kg):", runs["baseline"]["outer_radii_squared"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, help="Target checkout to compile (default: this checkout)")
    parser.add_argument("--dependency-repo", type=Path, help="Checkout supplying the same pinned Eigen and JSON")
    parser.add_argument("--boost-prefix", type=Path, help="Optional Boost prefix with include/ and lib/")
    args = parser.parse_args()
    repo = (args.repo or Path(git(Path(__file__).resolve().parent, "rev-parse", "--show-toplevel"))).resolve()
    print("Base commit:", git(repo, "rev-parse", "HEAD"), flush=True)
    print("Committed src tree:", git(repo, "rev-parse", "HEAD:src"), flush=True)
    changed = git(repo, "diff", "--name-only", "HEAD", "--", "src")
    if changed:
        print("Local src changes included in build:", changed.replace("\n", ", "), flush=True)
    print(subprocess.check_output(["g++", "--version"], text=True).splitlines()[0], flush=True)
    with tempfile.TemporaryDirectory(prefix="fs038-") as name:
        tmp = Path(name)
        binary = compile_fixture(repo, (args.dependency_repo or repo).resolve(),
                                 args.boost_prefix.resolve() if args.boost_prefix else None, tmp)
        runs = {}
        # One process per case isolates the production logger's global Boost sinks.
        for case in ("baseline", "mrao", "two_layer", "measurement"):
            folder = tmp / case
            subprocess.run([binary, case, folder], cwd=repo, stdout=subprocess.DEVNULL, check=True)
            runs[case] = json.loads((folder / "trace.json").read_text())
            check_logger(folder, runs[case]["ticks"])
        print(f"Boost {runs['baseline']['boost']}, dt = {runs['baseline']['dt']} s, 5 cycles per case")
        compare(runs)


if __name__ == "__main__":
    main()
