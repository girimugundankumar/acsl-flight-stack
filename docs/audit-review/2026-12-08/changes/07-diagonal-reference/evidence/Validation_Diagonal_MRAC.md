# Diagonal direct-MRAC validation

Repository: `andrealaffly/ACSL-flightstack-winged`. Base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. December 8, 2026.
No GitHub commit/push or target flight deployment.

## Outcome and scope

The direct geometric MRAC helper accepts three positive reference rates, forms
Kx0=-D J0 in the correct order, and enforces the offline consistency check during
configuration. It still adapts independent controller gains; no online physical
inertia estimate is formed. All five geometric implementations share this helper.

The delivered entrywise percentage is **unset** in every flight gain file.
Both the standalone preflight command and initialization reject it until supplied.
Absolute entrywise tolerances remain configurable; zero means zero additional
allowance. All numerical percentage examples below are test assumptions only.

Normal and AddressSanitizer/UndefinedBehaviorSanitizer runs each pass
**58,377 checks**, with identical logs and no reported sanitizer diagnostics.
The twelve normal/sanitized simulation CSVs are also identical. Successful
execution of the stress scenarios is distinct from successful tracking, as
detailed below. The suite comprises:

| Suite | Checks |
|---|---:|
| Attitude-command and geometric math | 18,508 |
| Shared signed/explicit-gradient adaptive laws | 13,000 |
| Direct matching, uncertainty certificate, projection and integration | 9,290 |
| Nine actual-source controller harnesses | 17,579 |

| Actual compiled controller source | Checks |
|---|---:|
| qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp | 2700 |
| qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp | 1003 |
| qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp | 1003 |
| qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp | 1003 |
| quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp | 2691 |
| quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp | 2694 |
| quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp | 2791 |
| quadm/control_algorithms/PID/PID_TD.cpp | 1003 |
| x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp | 2691 |

Actual-source harnesses use the production math, gains, filters, adaptation and
allocation but stub the logging backend and do not exercise ROS/PX4 transport.
They copy gain files into a temporary runtime tree, explicitly set a 10% test
bound there, and execute actual update/run cycles. The delivered files remain
unset. The normal-trajectory selection is temporary; global QUADM/NMPC lockstep
configuration is unchanged.

## New mathematical and configuration regressions

- 1,000 random full-SPD inertia cases inside a declared norm bound verify
  generalized matching and Lyapunov cancellation, including noncommuting J,D,
  active projection and arbitrary independent adaptive gains.
- Nominal Kx=-D J0 is checked explicitly. Reversing matrix order is detected.
- The certified damping lower bound is checked throughout the random inertia set.
- The full-SPD counterexample J=[[1,.9,0],[.9,1,0],[0,0,1]], D=diag(1,10,2)
  is rejected although both individual matrices are positive definite.
- Zero damping-certificate margin, oversized/nonfinite/negative uncertainty,
  nonpositive/nonfinite rates and inadequate inner gain radii are rejected.
- Equal diagonal entries reproduce the earlier scalar reference equations.
- Random symmetric entrywise perturbations verify the spectral-envelope bound;
  absolute tolerances permit uncertainty at nominal zero entries.
- Null/missing percentage, malformed/asymmetric/negative/nonfinite tolerances and
  malformed reference declarations are rejected. Scalar JSON compatibility still
  requires the explicit uncertainty declaration.
- Independent nonsymmetric gain evolution, reference warm start, full quadratic
  gyro representation and discrete gain-bound enforcement remain covered.

Five injected-defect tests use only temporary helper copies: wrong nominal
matrix order, bypassed damping certification, reversed Theta gradient, removed
protected attitude torque and reversed reference attitude feedback. Each is
required to fail the corresponding regression; see `negative_controls.log`.

## Offline command behavior

The actual delivered files return aggregate status false and a nonzero exit code
for all five unset percentages. This is the intended preflight gate, not a failed
implementation test. See `preflight_unset.json`.

Five temporary configurations with a declared 10% entrywise bound and zero
absolute tolerances pass. Five deliberately incompatible 100% declarations fail
with nonzero exit status. The test checks that no original gain files changed.
The checker compiles the same production helper and platform constants used by
controller configuration; QRBP uses its checked-in ZEDF9P=1 choice.

| Test configuration | D diagonal (1/s) | epsilon (kg m^2) | Robust damping lower bound (kg m^2/s) | Remaining Theta budget |
|---|---|---:|---:|---:|
| MRAC_GEOMETRIC / quadm | 35, 30, 5.5 | 0.0010617593 | 0.021234858 | 0.093629444 |
| MRAC_GEOMETRIC_2L / quadm | 35, 30, 30 | 0.0010617593 | 0.15473006 | 0.093629444 |
| MRAC_GEOMETRIC_NA_EBCI / quadm | 35, 30, 30 | 0.0010617593 | 0.15473006 | 0.093629444 |
| MRAC_GEOMETRIC / qrbp | 6.3, 5.4, 0.99 | 0.0027593795 | 0.0098526159 | 0.083443723 |
| MRAC_GEOMETRIC / x8 | 28, 24, 24 | 0.0016129749 | 0.28762951 | 0.09032215 |

These margins are conditional on the **test-only 10% assumption**. They do not
validate the actual aircraft's uncertainty. The remaining Theta budget is a
conservative allowance for additional matched coefficients, not a measured
bound on aerodynamic uncertainty.

## Rotational experiments and the saturation finding

| Scenario | Duration (s) | Final attitude error (deg) | Final rate error (rad/s) | Peak requested torque component (N m) |
|---|---:|---:|---:|---:|
| yaw_90 | 30 | 0.061969 | 2.19821e-05 | 0.934346 |
| yaw_minus_170 | 30 | 0.062317 | 2.53211e-05 | 0.305236 |
| yaw_179 | 30 | 0.061192 | 1.98434e-05 | 0.304868 |
| yaw_181 | 30 | 0.061558 | 2.30692e-05 | 0.306281 |
| coupled_with_rate | 30 | 0.043818 | 1.34164e-05 | 0.463979 |
| moving_reference | 30 | 0.079546 | 0.00010653 | 0.853226 |
| matched_features | 30 | 0.112393 | 0.000235767 | 0.853226 |
| sampled_2ms | 30 | 0.043998 | 1.33501e-05 | 0.463979 |
| torque_box_stress | 30 | 138.728255 | 2.86802 | 9.5021 |
| exact_yaw_180 | 30 | 180.000000 | 0 | 0 |
| bias_adaptive | 120 | 0.190451 | 5.4511e-05 | 0.024724 |
| bias_frozen | 120 | 1.856356 | 3.34291e-16 | 0.0246985 |

The QUADM example uses D=diag(35,30,5.5), a 2 ms integration step and a full
non-diagonal plant inertia within the explicit 10% entrywise test envelope.
The previous scalar experiment used a different perturbation parameterization;
these results are not a controlled scalar-versus-diagonal performance comparison.
True inertia is plant/test data only. Ideal gain admissibility is checked.

All unsaturated adaptive cases meet the final thresholds of 0.01 rad attitude
error and 0.01 rad/s desired-rate error. Exact-model continuous adaptive cases
have no positive recorded energy increment (acceptance tolerance 1e-7).
The sampled case holds torque for each plant step and invokes the actual
command/advance implementation. Projection bounds are checked throughout.
The 120 s matched-bias comparison reduces final attitude error from about
1.856 degrees with frozen gains to 0.190 degrees with adaptive gains.

**The torque-box stress case does not track successfully.** With component
limits of +/-0.08 N m, it ends at about 138.728 degrees error and 2.868 rad/s
rate error, clips in 12,129 of 15,000 steps, and reaches a requested component
of 9.502 N m. Its largest positive energy increment is about 0.05893.
The test returns success for execution/finite-state/projection checks; it has
never asserted convergence for the saturation stress case. This result is
explicitly retained as an open YAW-05 tuning/saturation deployment blocker.
It is not included among the successful tracking cases. The stress limit is
an imposed torque box, not a characterized motor-allocation envelope.

The exact half-turn remains at 180 degrees with zero torque/rate. YAW-06 remains
open. Neither a successful near-half-turn test nor a passed uncertainty check
removes that equilibrium.

## Reproduction

From the repository root:

```bash
python src/acsl_flight/test/check_direct_mrac_preflight.py --platform quadm
python src/acsl_flight/test/run_yaw_controller_tests.py --boost-include BOOST_INCLUDE
ASAN_OPTIONS=detect_leaks=0 python src/acsl_flight/test/run_yaw_controller_tests.py --boost-include BOOST_INCLUDE --sanitize
python src/acsl_flight/test/run_attitude_reference_simulation.py
ASAN_OPTIONS=detect_leaks=0 python src/acsl_flight/test/run_attitude_reference_simulation.py --sanitize
```

The first command intentionally fails until the selected flight percentages are
set. Use `--platform quadm --gains PATH` to check one variant. Add
`--boost-include BOOST_INCLUDE` to the preflight command when needed.
The two delivery scripts `validate_preflight_cli.py` and
`negative_control_validation.py` reproduce the CLI and injected-defect checks
using temporary files; their docstrings specify arguments.

Environment: GCC 14.2, C++17, repository Eigen/JSON, Boost 1.83 headers for the
standalone harnesses. The production target expects Boost 1.86. Leak detection
is disabled in sanitizer runs and is not claimed as validation.

## Remaining limits

No full ROS/colcon build, production logging build, flight scheduler/timing,
PX4 acceptance/takeover, full-aircraft SIL/HIL or hardware flight test was run.
The check certifies only the declared inertia/reference/projection conditions.
It cannot establish whether an empirical bound is true, infer unmodeled moments,
certify actuator feasibility, or establish a sampled/saturated coupled-aircraft
theorem. Existing frame and initialization fixes are retained without claiming
new deployed-stream validation. The supplied manuscript is unchanged.

## Patch and archive integrity

The cumulative patch from the base and the incremental patch from the previous
direct-MRAC package both apply successfully to fresh trees. Each reproduces all
75 cumulative files byte-for-byte. This revision changes 16 paths and deletes
none relative to the previous direct-MRAC package. The removed physical-inertia
helper remains absent. `git diff --check` and ZIP CRC validation pass; the archive
contains a SHA-256 manifest. All five archived flight percentages remain null.
