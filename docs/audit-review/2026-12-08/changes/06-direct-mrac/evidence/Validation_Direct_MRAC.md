# Direct MRAC validation

Repository: `andrealaffly/ACSL-flightstack-winged`. Local base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. December 8, 2026.
No GitHub push, target deployment or flight test.

## Executed scope

The replacement is direct controller-gain MRAC in five geometric implementations,
not online plant/inertia identification. The shared implementation, actual-source
harnesses, simulations, scripts, CSV results and logs are included in the package.
The retained filenames `test_attitude_reference_mrac.cpp`,
`simulate_attitude_reference.cpp` and `run_attitude_reference_simulation.py` now
contain direct-MRAC tests; they do not test the removed physical-estimation mode.

Normal execution and a separate AddressSanitizer/UndefinedBehaviorSanitizer run
each passed **57,239 checks**, with no reported sanitizer diagnostics. Their
check logs are identical. The twelve normal and sanitized rotational simulations
also passed and produced identical CSV results. The checks comprise:

| Suite | Checks |
|---|---:|
| Attitude-command, frame-transport and gradient math | 18,508 |
| Signed/explicit-gradient adaptive updates | 13,000 |
| Direct MRAC matching, Lyapunov inequality and integration | 8,162 |
| Nine actual-controller source harnesses combined | 17,569 |

| Actual compiled controller source | Checks |
|---|---:|
| qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp | 2698 |
| qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp | 1003 |
| qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp | 1003 |
| qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp | 1003 |
| quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp | 2689 |
| quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp | 2692 |
| quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp | 2789 |
| quadm/control_algorithms/PID/PID_TD.cpp | 1003 |
| x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp | 2689 |

The harness uses actual controller math, gain files, filters, adaptation,
allocation and trajectory implementation. It substitutes the logging backend,
relaxes private access only in temporary test headers, and selects the normal
trajectory path in a temporary configuration. It does not modify the repository's
QUADM/NMPC lockstep build selection and does not exercise ROS/PX4 transport.

New direct-mode checks cover default selection, independent gains, complete
regressors, protected attitude torque, scalar reference dynamics, warm start,
projection bounds, real update/run cycles and allocation input. Old rotational
states are frozen; the two-layer translational tail remains active. Legacy
regressions are exercised explicitly for comparison. Additional nonzero-state
checks exercise geometric outer-loop leakage and the two-layer Kg update with
its negative regressor.

## Mathematical checks

The direct core tests include 1,000 randomized full-SPD-inertia cases. Each uses
an independently computed physical cross product for gyroscopic torque, random
attitude/reference signals, arbitrary independent gain offsets and active
projection. They check the matching equation and joint Lyapunov inequality,
finite-difference attitude-potential derivatives, full quadratic representation,
and independent nonsymmetric gains. Single-axis rotation tests include the square-
rate terms omitted by the earlier three-cross-product regressor.

Tests also cover measured-rate initialization, RK4 advancement, rejection of a
second advance without a new command, discrete outer gain bounds, invalid
configuration and improper rotations. The independent gain checks reject treating
Kx and Kr as algebraically linked parts of a physical inertia estimate.

Three negative controls mutate temporary helper copies: reverse the Theta
adaptation gradient, remove protected attitude torque, and reverse reference
attitude feedback. Each must fail the direct-MRAC tests. See `negative_controls.log`.

These checks support the supplied derivation; numerical identities are not a
substitute for its assumptions or a full-aircraft theorem.

## Rotational simulations

| Scenario | Duration (s) | Final attitude error (deg) | Final desired-rate error (rad/s) | Peak requested torque component (N m) |
|---|---:|---:|---:|---:|
| yaw_90 | 30 | 0.203812 | 7.91928e-05 | 0.934346 |
| yaw_minus_170 | 30 | 0.186083 | 7.40673e-05 | 0.162248 |
| yaw_179 | 30 | 0.336453 | 0.000135978 | 0.0163066 |
| yaw_181 | 30 | 0.226466 | 9.10714e-05 | 0.0163066 |
| coupled_with_rate | 30 | 0.245459 | 0.000102706 | 0.589264 |
| moving_reference | 30 | 0.001641 | 7.57209e-06 | 0.836945 |
| matched_features | 30 | 0.223408 | 0.000406447 | 0.836945 |
| sampled_2ms | 30 | 0.245308 | 0.000102617 | 0.589264 |
| torque_box_stress | 30 | 0.228318 | 9.43128e-05 | 0.589264 |
| exact_yaw_180 | 30 | 180.000000 | 0 | 0 |
| bias_adaptive | 120 | 0.299573 | 7.17097e-05 | 0.0242443 |
| bias_frozen | 120 | 1.856356 | 1.21585e-15 | 0.0242264 |

The simulated plant uses full SPD inertia different from nominal, including
products of inertia. True inertia is plant/test data only. The controller uses
independent direct gains initialized from fixed nominal centers. The ideal gains
are checked to lie in the configured inner projection sets. Scenarios include
constant matched torque bias, bounded time-varying features with constant unknown
coefficients, moving references and nonzero initial rates.

The integration step is 2 ms. Most scenarios integrate continuous plant/controller
ODEs together. `sampled_2ms` instead holds torque for the plant step and invokes
actual `command()`/`advance()` with held sampled inputs. Gain bounds are checked
throughout. Unsaturated adaptive cases meet final attitude and desired-rate error
thresholds of 0.01 rad and 0.01 rad/s respectively. Continuous exact-model adaptive
cases have no positive recorded energy step; the tolerance is 1e-7. Sampled,
clipped and frozen-gain cases are excluded from that monotonicity assertion.

The constant-bias comparison uses a 120 s run and the same plant, initial
condition and nominal gain centers. Adaptation reduces final attitude error from
about 1.856 deg to 0.300 deg. This demonstrates useful controller adaptation in
that test; it does not demonstrate physical-parameter identification.

The torque-box stress case clips components to +/-0.08 N m for 109 steps and
shows a maximum positive energy increment of 0.000226073. It is a stress example,
not a saturation theorem or the actual motor allocator. The unconstrained peak
request reaches 0.934346 N m, so actuator-feasible tuning is still required.
The exact 180-degree case remains at pi with zero rate/torque, as expected from
YAW-06. Near-half-turn recovery does not close the exact equilibrium limitation.

## Shared leakage and source audit

The migration inventory lists all 37 old-helper callers, original gradient
orientation and the 13 additional leakage-sign corrections. All original gradient
signals are retained. The old API has zero remaining production callers.
The two-layer Kg negative-regressor case is explicitly retained and tested.

Nine actual-source harnesses compile the affected geometric and QRBP rate-family
sources. BACKSTEPPING_GEOMETRIC and NMPC_HYBRID are not fully compiled by this
harness; their migrated calls are covered by shared helper mathematics and source
inventory, not a production controller build. The caller migration does not
establish matching or stability of those separate controller architectures.

Static logging checks verify matching header/data insertion for all three direct
matrices and five flags in five logger sources. The production logging backend
is not compiled or exercised. The obsolete physical helper is removed and the
five gain files select `direct_mrac_v1`.

## Reproduction and environment

Run from the repository root, replacing BOOST_INCLUDE with a directory containing
`boost/` when it is not installed system-wide:

```bash
python src/acsl_flight/test/run_yaw_controller_tests.py --boost-include BOOST_INCLUDE
ASAN_OPTIONS=detect_leaks=0 python src/acsl_flight/test/run_yaw_controller_tests.py --boost-include BOOST_INCLUDE --sanitize
python src/acsl_flight/test/run_attitude_reference_simulation.py
ASAN_OPTIONS=detect_leaks=0 python src/acsl_flight/test/run_attitude_reference_simulation.py --sanitize
```

Environment: GCC 14.2, C++17, repository Eigen/JSON, and Boost 1.83 headers for
standalone tests. The target expects Boost 1.86. AddressSanitizer and
UndefinedBehaviorSanitizer runs use leak detection disabled; do not interpret
that as leak validation. The package includes final normal/sanitized logs and
normal/sanitized simulation CSVs.

## Not established

- Full ROS/colcon production builds, deployed logging, PX4 command acceptance,
  flight scheduling/timing, actuator calibration, faults and takeover behavior.
- Full-aircraft SIL/HIL or flight performance on QUADM, QRBP or X8.
- Ideal-gain admissibility for every payload/configuration, universal gain tuning,
  robustness to arbitrary filtering/aerodynamics, unknown actuator effectiveness,
  or a sampled/saturated coupled outer/inner-loop theorem.
- Global attitude recovery or physical-parameter convergence.

Previous common-frame and activation checks are retained in the cumulative source
and their earlier reports; this revision does not claim a new deployed-stream
validation. The updated audit keeps YAW-04/06/07/10/11/12/14 and remaining YAW-05
validation tasks open. The supplied manuscript is unedited.

## Delivery integrity

Both cumulative and incremental patches applied successfully to fresh base trees.
Each route reproduced all 72 cumulative files byte-for-byte and removed the
superseded physical-inertia helper. This revision changes 42 paths relative to
the previous experimental package, including that deletion. `git diff --check`
passed. The ZIP passes CRC validation and contains a SHA-256 manifest for its
contents. See `patch_validation.log` and the change inventory.
