# YAW-13 validation

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee` with the preceding common-frame and
YAW-05/07/08 corrections. No GitHub push or remote edit was performed.

## Executed checks

The normal targeted run passed **24,663 checks**:

| Component | Checks | Result |
|---|---:|---|
| Shared mathematical tests | 18,508 | PASS |
| QRBP MRAC_GEOMETRIC | 1,231 | PASS |
| QUADM MRAC_GEOMETRIC | 1,231 | PASS |
| QUADM MRAC_GEOMETRIC_2L | 1,231 | PASS |
| QUADM MRAC_GEOMETRIC_NA_EBCI | 1,231 | PASS |
| X8 MRAC_GEOMETRIC | 1,231 | PASS |

**The same 24,663 checks also passed under AddressSanitizer and
UndefinedBehaviorSanitizer**, with no reported findings. Leak detection was
disabled (`ASAN_OPTIONS=detect_leaks=0`); memory leaks were not checked.

Additional checks, counted separately: the negative-control test rejects the
previous gradient formula; all five checked-in gain configurations satisfy the
positive-weight, positive-definite Kp and positive symmetric damping conditions
used in the ideal nominal proof. `gain_conditions.json` contains the numerical
values. These conditions do not establish feasibility of actuator commands.

The previous common-frame and Euler-controller suites were not rerun in this
batch because their runtime paths were unchanged. Their prior results are
historical evidence, not newly executed checks and are not added to this total.
The new shared-helper run does repeat its earlier force/feedforward regressions.

## What changed in testing

The helper tests add 2,000 randomized sets of four independent properties:

1. A centered directional derivative of the potential equals the corrected
   error paired with the body-coordinate perturbation.
2. The corrected error equals Q^T times the former desired-coordinate error.
3. A common rotation of measured and desired world attitudes leaves the error
   unchanged.
4. Isotropic weighting retains the existing normalization.

Three further assertions demonstrate a nonprincipal half-turn counterexample:
the weighted gradient is nonzero, the old error points oppositely, and their
kinematic gradient-flow directions have opposite potential-derivative signs.

Each actual-controller suite adds 200 coupled-rotation checks of the potential
derivative, 200 nominal energy-identity checks with nonzero reference-model lag,
12 single-axis normalization checks and one matched nominal energy-descent check.
Earlier torque/reference consistency and principal-half-turn checks remain.

The negative control builds a temporary copy of the production helper with the
old expression deliberately restored. The same independent potential-derivative
test must fail. It does not modify the checkout. Its expected failure is recorded
as a successful sensitivity check, not a production test failure.

## Reproduction

From the patched checkout, with pinned Eigen/JSON submodules and Boost headers:

```bash
python3 src/acsl_flight/test/run_yaw_controller_tests.py --only MRAC_GEOMETRIC
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_yaw_controller_tests.py --only MRAC_GEOMETRIC --sanitize
python3 /path/to/verify_yaw13_regression.py --repo .
```

This environment additionally used
`--boost-include /workspace/scratch/3b42163ce564/yaw0508-deps/usr/include` for the
controller runs. The compiler was g++ 14.2.0, C++17, with Boost 1.83 headers and
repository-pinned Eigen/JSON. The production CMake requests Boost 1.86; this is
not a complete production dependency/build validation.

The runner compiles actual controller sources, parameter readers and checked-in
gains, together with actual normal-flight polynomial trajectory code. It
substitutes no-op logging and temporarily exposes private members for inspection.
The tests invoke selected actual methods; they do not integrate the full
adaptive aircraft. Repository build selections are unchanged.

## Patch checks and limitations

The delivery contains an incremental patch against the preceding YAW-05–08
package and a cumulative patch against the original audited commit. Both passed
actual application and byte comparison of all 45 cumulative edited files.
`git diff --check` passed. Archive CRC and SHA-256 manifest verification passed.

YAW-13's gradient/frame identity is verified. The supplied mathematical argument
establishes a nominal invariant-region/convergence result only under its explicit
ideal assumptions. It does not close full MRAC matching, initialization, finite
filter bandwidth, robustification, saturation or uncertainty analysis.
YAW-06 remains an open design task. ROS/PX4 builds, SIL/HIL, actuator/bench and
flight validation remain pending.
