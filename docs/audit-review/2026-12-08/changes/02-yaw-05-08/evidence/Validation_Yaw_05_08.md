# Validation — YAW-05–08 controller revision

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee` plus the delivered common-frame fixes.  
Date: December 7, 2026 (America/New_York). No changes pushed to GitHub.

## Completed normal runs

**18,607 new checks passed**, executing the actual nine affected controller
sources and independent mathematical regressions. **11,255 common-frame checks
also passed** on the combined checkout, for **29,862 checks across these normal
runs**. Counts are individual assertions; they are not independent flight
experiments or a statistical reliability estimate.

| Component | Checks | Result |
|---|---:|---|
| Shared mathematical tests | 10,505 | PASS |
| QRBP MRAC_GEOMETRIC | 818 | PASS |
| QUADM MRAC_GEOMETRIC | 818 | PASS |
| QUADM MRAC_GEOMETRIC_2L | 818 | PASS |
| QUADM MRAC_GEOMETRIC_NA_EBCI | 818 | PASS |
| X8 MRAC_GEOMETRIC | 818 | PASS |
| QRBP MRAC_OBSERVER | 1,003 | PASS |
| QRBP MRAC_OMEGA | 1,003 | PASS |
| QRBP PID_OMEGA | 1,003 | PASS |
| QUADM PID | 1,003 | PASS |
| Previous frame/snapshot/activation core | 11,152 | PASS |
| Previous four/eight-motor node adapters | 92 | PASS |
| Actual flight configuration reader | 11 | PASS |

## Sanitized runs

**All 18,607 new checks also passed with AddressSanitizer and
UndefinedBehaviorSanitizer**, including all nine actual controller implementations
in normal-flight trajectory mode. No ASan/UBSan findings were reported. Leak
detection was disabled (`ASAN_OPTIONS=detect_leaks=0`); memory leaks were not
checked. The independent mathematical sanitizer run also passed its 10,505
checks; those repeat checks are not added to the totals above.

## What the new tests establish

The independent mathematical tests include 2,000 randomized positive-definite,
possibly nondiagonal inertia cases, finite-angle force inversion and force
reconstruction, desired-yaw wrap invariance, zero/near-zero force and pure-lateral
force behavior, and the former 20-degree-pitch counterexample. An additional
500 centered-difference checks validate the derivative of a desired angular
velocity transported into a moving body frame.

Each geometric-controller test compiles the entire actual implementation with
its actual parameter reader, checked-in gain file, differentiators, adaptive
laws, projection and allocation code. The exercised methods verify:

- The actual desired-attitude/filter method passes its component derivative to
  `alpha_d` without the extra transport term.
- 200 arbitrary attitude/rate/reference cases satisfy the nominal rigid-body
  rate-error equation after aerodynamic cancellation where applicable.
- The reference-model derivative has the intended component-error dynamics.
- The adaptive regressor receives the corrected baseline torque.
- Positive yaw acceleration yields positive nominal torque at zero errors.
- The actual smooth attitude-error curve and all three principal-axis half-turn
  equilibria remain as documented for YAW-06.

Each Euler-controller test exercises actual `update()` with a nontrivial
quaternion, and actual `compute_u1_eta_d()` over 200 requested force/desired-yaw
cases with independent measured attitudes. It checks recovered roll, pitch,
thrust, reconstructed force and preserved body-force diagnostics, plus the
zero-force fallback and first-call initialization.

## Test substitutions and boundaries

The actual controllers and normal-flight polynomial trajectory implementation
are compiled and executed. The runner temporarily exposes target-class private
members for inspection and uses a no-op logging backend. The actual controller
math is not replaced by a mock. Tests call selected production methods directly;
they do not run a complete flight or integrate the full adaptive closed loop.

The test-only configuration selects `SIMULATION_LOCKSTEP=0`. Repository build
selections remain unchanged. The earlier common-frame adapter suite continues
to use its documented ROS transport and recording-controller substitutes; do
not confuse that suite with these actual-controller tests.

The local compiler was g++ 14.2.0 with C++17. Eigen and JSON use the repository's
pinned submodules; Boost 1.83 headers were downloaded into a temporary dependency
directory for these standalone tests. This is not a build against the complete
production dependency set (whose CMake currently requests Boost 1.86), and no
ROS/colcon application or logging backend was built here.

Sanitizer runs disable leak detection because of this environment's ptrace
constraints. They are not leak checks. Compiler and runtime logs are supplied
without claiming hardware, ROS/DDS or PX4 coverage.

## Reproduction

With pinned submodules and Boost headers available, run from the patched root:

```bash
python3 src/acsl_flight/test/run_yaw_controller_tests.py
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_yaw_controller_tests.py --sanitize
python3 src/acsl_flight/test/run_common_frame_tests.py --adapters
```

In this environment the first two commands also used
`--boost-include /workspace/scratch/3b42163ce564/yaw0508-deps/usr/include`.
That path is an environment detail, not a required deployment path. The runner
uses normal trajectory mode by default. `--core-only`, `--only <path substring>`
and `--trajectory-mode lockstep` are available for targeted investigations.

The additional `diagnose_remaining_yaw.py --repo <checkout>` reproduces the
new weighted-gradient concern and verifies that the separate backstepping
expression remains in the source. Its JSON result is included; these diagnostic
values are separate from the assertion counts above.

## Patch and package validation

- `git diff --check`: PASS.
- Cumulative patch applied to a fresh archive of the audited commit: PASS.
- Incremental patch applied after the preceding common-frame patch: PASS.
- Both application routes reproduce all **43 cumulative files** byte for byte.
- This revision changes/adds **21 files**, listed in `changed_files.json`.
- Archive CRC and SHA-256 manifest verification: PASS.

## Remaining gates

1. Reconcile adaptive matching and the weighted attitude-error convention with
   the intended proof. The nominal torque and derivative identities are now
   consistent; this is not a certification of the complete MRAC law.
2. Address the newly recorded separate backstepping feedforward discrepancy.
3. Review downstream finite-angle Euler torque inversion, singularities,
   differentiator/reference initialization, trajectory smoothness, nonfinite
   command handling and saturation/anti-windup as separate concerns.
4. Build each intended production platform/controller with ROS/PX4 dependencies;
   confirm normal-flight selection, mission frame and deployed source revision.
5. Validate actual data replay, PX4 arming and fault takeover, restrained bench
   checks, then normal-path closed-loop SIL/HIL and controlled flight. Separate
   initial-heading sweeps from actual commanded-yaw-error sweeps.

YAW-05 is corrected at the nominal implementation level; its complete adaptive
validation remains open. YAW-06 is documented/tested and deliberately retained.
YAW-07 and YAW-08 implementation defects are corrected with regressions. None of
these results establish global attitude recovery or resolve every reported
large-yaw flight failure.
