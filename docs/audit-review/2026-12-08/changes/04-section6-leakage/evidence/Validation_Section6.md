# Section 6 rotational MRAC validation

Repository: `andrealaffly/ACSL-flightstack-winged`. Base commit:
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`, with the preceding corrections
through YAW-13. No GitHub pushes or remote edits were performed.

## Results

Both the normal run and the AddressSanitizer/UndefinedBehaviorSanitizer run
passed **43,205 checks each**, with no sanitizer findings. Leak detection was
disabled (`ASAN_OPTIONS=detect_leaks=0`), so leaks were not tested.

| Suite | Checks per run | Result |
|---|---:|---|
| Existing attitude/force/feedforward mathematics | 18,508 | PASS |
| New signed adaptive-update mathematics | 11,000 | PASS |
| QRBP MRAC_GEOMETRIC | 1,937 | PASS |
| QUADM MRAC_GEOMETRIC | 1,937 | PASS |
| QUADM MRAC_GEOMETRIC_2L | 1,937 | PASS |
| QUADM MRAC_GEOMETRIC_NA_EBCI | 1,937 | PASS |
| X8 MRAC_GEOMETRIC | 1,937 | PASS |
| QRBP MRAC_OBSERVER | 1,003 | PASS |
| QRBP MRAC_OMEGA | 1,003 | PASS |
| QRBP PID_OMEGA | 1,003 | PASS |
| QUADM PID | 1,003 | PASS |

The four Euler-family controller runs repeat their existing regressions; they
are not claims that their adaptive laws were repaired in this revision.
The common-frame suite was not rerun because its code was unchanged; its prior
results are not included in these totals.

The signed-update tests use 1,000 randomized SPD Gamma matrices, regressors,
adaptive signals and nonzero parameter matrices. They verify both gradient
signs by cross-term cancellation, leakage dissipation in the Gamma-inverse
metric, zero-gate and zero-signal behavior, full-update gating and owning returns
when passed Eigen expressions. Cross-term tests use scalar input effectiveness;
they do not test or certify the existing matrix projection.

Each actual geometric controller adds 100 nonzero-adaptive-state cases inside
the projection's inner ball, testing Kx/Kr/Theta leakage separately from the
gradient, the gate thresholds and the absence of projection interference. Six
additional checks reproduce the rate/attitude matching conflict, the excluded
identity baseline block and the weighted-projection counterexample.

These six checks document **open issues**. In particular, the deliberately
injected identity baseline block is outside the configured projection bound;
this is an algebraic sensitivity test, not a reachable-state or flight test.

A separate negative-control build restores the former Theta anti-leakage in a
temporary header. The energy-dissipation test rejects it as expected. The
production checkout is not mutated. See `negative_control.log`.

## Reproduction

With the repository's pinned Eigen/JSON submodules and installed Boost headers:

```bash
python3 src/acsl_flight/test/run_yaw_controller_tests.py
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_yaw_controller_tests.py --sanitize
python3 /path/to/verify_leakage_regression.py --repo .
```

For helper-only tests, use `--core-only`. For just the five geometric controllers,
use `--only MRAC_GEOMETRIC` (the two mathematical suites still run).
The new standalone helper test is also registered under BUILD_TESTING in CMake.

This run used g++ 14.2.0, C++17, repository-pinned Eigen and JSON, and locally
extracted Boost 1.83 headers supplied through
`--boost-include /workspace/scratch/3b42163ce564/yaw0508-deps/usr/include`.
Production CMake requests Boost 1.86. ROS/colcon and a full production dependency
build were not available, and that build remains unvalidated.

The runner compiles actual controller sources, actual parameter loading and
gains, the Lyapunov solver and the normal-flight polynomial trajectory. Only
logging is replaced, and a temporary header exposes private members to the test.
It invokes selected methods, not the full aircraft/RK4 closed loop. NA_EBCI's
extra torque is disabled for the common-law checks; its full robust behavior
is not covered by this suite.

## Source and package integrity

`git diff --check` passes. The gain inventory confirms positive scalar-identity
rotational Gamma matrices, sigma_Theta=0.5 and Theta radii 0.15/0.25 in all five
configurations. The manuscript SHA-256 is recorded for reference; its bytes were
not edited. `remaining_legacy_callers.txt` lists 13 positive-Gamma old-helper
call sites still requiring control-sign review and nonzero-state testing.

Both incremental and cumulative patches were applied to fresh base archives,
then every cumulative delivered file was compared byte-for-byte with this
checkout. See `patch_validation.log` and `changed_files.json` for exact counts
and inventory. The ZIP CRC and SHA-256 manifest were also verified.

## What this establishes

The five geometric rotational updates now have the correct damping sign for
e-modification, while retaining the required gradient signs. Earlier nominal
frame, feedforward and force-construction regressions continue to pass.
The supplied Section 6 now anchors the matching/projection audit.

This does not close YAW-05's full adaptive proof, YAW-06's large-error design,
reference/filter activation, uncertainty and residual bounds, actuator clipping,
or normal-path ROS/PX4/SIL/HIL/flight validation. Current build selections remain
SIMULATION_LOCKSTEP=1 and QUADM/NMPC; they were not changed for deployment.
