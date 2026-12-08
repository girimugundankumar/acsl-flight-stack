#!/usr/bin/env python3
"""Compile/run production C++ frame, snapshot and activation tests without ROS.

Requires g++ and the repository's initialized Eigen submodule.
Run from any directory: python3 path/to/test/run_common_frame_tests.py
Optional: --sanitize (AddressSanitizer + UndefinedBehaviorSanitizer).
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument("--sanitize", action="store_true")
parser.add_argument("--adapters", action="store_true", help="also test actual node source with test-only ROS/controller substitutes")
args = parser.parse_args()
package = Path(__file__).resolve().parents[1]
eigen = package / "include/utils/eigen"
if not (eigen / "Eigen/Core").exists():
    raise SystemExit("Initialize the repository Eigen submodule before running.")
with tempfile.TemporaryDirectory(prefix="acsl-frame-tests-") as tmp:
    binary = Path(tmp) / "test_control_frame"
    command = [os.environ.get("CXX", "g++"), "-std=c++17", "-O1", "-g",
               "-Wall", "-Wextra", "-Wpedantic", "-Werror", "-pthread",
               "-isystem", str(eigen)]
    for directory in ["read_pix", "vehicle_class", "control"]:
        command += ["-I", str(package / "include" / directory)]
    if args.sanitize:
        command += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    command += [str(package / "test/test_control_frame.cpp"),
                str(package / "src/vehicle_class/vehicle_class.cpp"), "-o", str(binary)]
    print("Compiling production frame/snapshot/activation tests", flush=True)
    subprocess.run(command, check=True)
    subprocess.run([str(binary)], check=True)
    if args.adapters:
        json_headers = package / "include/utils/json/include"
        if not (json_headers / "nlohmann/json.hpp").exists():
            raise SystemExit("Initialize the repository JSON submodule before adapter tests.")
        for motors in [4, 8]:
            adapter_binary = Path(tmp) / ("node_adapters_" + str(motors))
            flags = ["-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Wpedantic", "-Werror", "-pthread"]
            if args.sanitize:
                flags += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
            adapter_command = [os.environ.get("CXX", "g++"), *flags,
                               "-DTEST_MOTOR_COUNT=" + str(motors),
                               "-I", str(package / "test/stubs"),
                               "-isystem", str(eigen), "-isystem", str(json_headers)]
            for directory in ["read_pix", "vehicle_class", "control", "flight_params", "config", "utils/flightstack_helpers"]:
                adapter_command += ["-I", str(package / "include" / directory)]
            adapter_command += [str(package / p) for p in [
                "test/test_node_adapters.cpp", "src/read_pix/read_pix.cpp",
                "src/control/control.cpp", "src/vehicle_class/vehicle_class.cpp"]]
            adapter_command += ["-o", str(adapter_binary)]
            print("Compiling actual node source with test transport/controller:", motors, "motors", flush=True)
            subprocess.run(adapter_command, check=True)
            subprocess.run([str(adapter_binary)], check=True)
        config_binary = Path(tmp) / "flight_config"
        config_command = [os.environ.get("CXX", "g++"), *flags,
                          "-isystem", str(eigen), "-isystem", str(json_headers)]
        for directory in ["read_pix", "vehicle_class", "flight_params", "utils/flightstack_helpers"]:
            config_command += ["-I", str(package / "include" / directory)]
        config_command += [str(package / p) for p in [
            "test/test_flight_config.cpp", "src/flight_params/flight_params.cpp"]]
        config_command += ["-o", str(config_binary)]
        print("Compiling actual configuration reader tests", flush=True)
        subprocess.run(config_command, check=True)
        subprocess.run([str(config_binary), str(package / "params/flight_params/flight_main_params.json"), tmp],
                       cwd=package.parents[1], check=True)
