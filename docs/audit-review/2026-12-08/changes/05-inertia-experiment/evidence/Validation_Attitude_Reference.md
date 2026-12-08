# Attitude-reference validation

Repository: andrealaffly/ACSL-flightstack-winged. Local revision follows the
Section 6 package on base 8fabec381e4d7c99f294abab89f065e5fe0cb8ee. No push.

## Mathematical and actual-source tests

**51,708 checks passed per normal/sanitized configuration.** AddressSanitizer and
UndefinedBehaviorSanitizer reported no findings; leak detection was disabled
with ASAN_OPTIONS=detect_leaks=0. These counts include retained regressions.

| Component | Checks per configuration |
|---|---:|
| Attitude/force/feedforward mathematics | 18,508 |
| Signed adaptive-update mathematics | 11,000 |
| New attitude-reference mathematics and state handling | 5,143 |
| QRBP MRAC_GEOMETRIC | 2,596 |
| QUADM MRAC_GEOMETRIC | 2,587 |
| QUADM MRAC_GEOMETRIC_2L | 2,588 |
| QUADM MRAC_GEOMETRIC_NA_EBCI | 2,687 |
| X8 MRAC_GEOMETRIC | 2,587 |
| Four retained Euler-family suites, 1,003 each | 4,012 |

The new mathematical suite checks 1,000 randomized coupled-attitude/rate cases:
full inertia-regressor reconstruction, the physical rate-error equation, an
independent potential derivative and the joint Lyapunov inequality including
projection. It also checks off-diagonal square-rate terms in isolation, first-
sample warm start, internal advancement, invalid configuration/input rejection,
outer-boundary invariance and high-adaptation-rate discrete parameter bounds.
After refining the pure-spin regression to isolate gyroscopic terms from
acceleration, the mathematical suites were rerun in both configurations; those
final results are in math_final.log and math_final_sanitized.log. Counts are
unchanged and are not added twice to the total.

Each of the five actual geometric source suites selects the new design using
its real gain-file settings, tests 100 nonzero-state cases, checks physical
matching and allocator input, verifies old rotational-state freezing and 2L
translational-state preservation, and executes two actual update()/run() cycles.
The new reference survives old RK unpacking and advances once per run. QRBP's
nominal aerodynamic torque is included. NA_EBCI's old rotational term is excluded
in the new mode even with its legacy enable flag set. The outer-loop EBCI path
is not claimed as validated by this rotational proof.

The runner uses actual controller and normal-flight trajectory sources, actual
gains and Lyapunov solver. Only logging is replaced and access specifiers are
relaxed in temporary test headers. Separate source checks verify nine matching
new logger header/data fields in each logger. Logger runtime and production
logging dependencies are not exercised by these tests.

Negative controls independently remove the reference attitude term and torque
attitude term in temporary headers. The tests reject both mutations. No
production file is mutated by those checks. The common-frame suite was not
rerun because its source was unchanged; its historical checks are not included.

## Rotational closed-loop simulations

Nine scenarios each run for 30 seconds with a 2 ms step, in both normal and
sanitized builds. Normal and sanitized results agree within checked tolerances.
The plant uses QUADM nominal inertia plus a constant full symmetric relative
inertia perturbation, including all off-diagonal terms. Its parameter vector is
[0.04,-0.03,0.02,0.035,-0.04,0.015], which lies in the configured inner ball.
Parameter identification is not required or claimed.

| Scenario | Final attitude error (rad) | Peak requested component torque (Nm) | Result |
|---|---:|---:|---|
| yaw_90 | <1e-7 (numerical resolution) | 0.934346 | Convergence criterion passed |
| yaw_minus_170 | <1e-7 (numerical resolution) | 0.694709 | Convergence criterion passed |
| yaw_179 | <1e-7 (numerical resolution) | 0.695142 | Convergence criterion passed |
| yaw_181 | <1e-7 (numerical resolution) | 0.695148 | Convergence criterion passed |
| coupled_with_rate | <1e-7 (numerical resolution) | 0.643468 | Convergence criterion passed |
| moving_reference | 1.6693877e-05 | 0.853226 | Convergence criterion passed |
| sampled_2ms | <1e-7 (numerical resolution) | 0.649778 | Convergence criterion passed |
| torque_box_stress | <1e-7 (numerical resolution) | 1.17224 | Recovered; energy increased during clipping |
| exact_yaw_180 | 3.1415927 | 0 | Retains YAW-06 equilibrium |


Continuous unsaturated cases use coupled plant/reference/adaptation RK4. The
sampled case holds the torque for 2 ms and advances the production module's
internal states with sampled measurements. The remaining energy increases in
unsaturated tests are roundoff-sized. The 179°/181° cases are empirical recovery
tests; with the included initial parameter-error energy they lie outside the
strict sufficient sublevel bound stated in the design report. They do not
extend that theorem's certified domain.

The torque-box stress clips each component to +/-0.08 Nm. It clips for 2,361
steps (4.722 seconds), reaches a peak requested component of about 1.17224 Nm,
and has a maximum one-step energy increase of about 0.00636977. It eventually
recovers in this scenario. This is evidence of the saturation limitation, not a
proof of constrained stability or validation of the actual motor mixer.

These are rotational-only models: no translational loop, rotor dynamics,
estimator delay/noise, uncertain aerodynamic residual or PX4 transport is
simulated. Requested torque peaks are reported, not asserted feasible.
Exact 180° yaw remains an equilibrium. General arbitrary-attitude recovery
and YAW-06 remain open.

## Reproduce

From the patched checkout with pinned Eigen/JSON and Boost headers available:

```bash
python3 src/acsl_flight/test/run_yaw_controller_tests.py
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_yaw_controller_tests.py --sanitize
python3 src/acsl_flight/test/run_attitude_reference_simulation.py > rotational_simulation.csv
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_attitude_reference_simulation.py --sanitize > rotational_simulation_sanitized.csv
python3 /path/to/verify_reference_negative_controls.py --repo .
```

The actual-source runner used the additional option
--boost-include /workspace/scratch/3b42163ce564/yaw0508-deps/usr/include.
Environment: g++ 14.2.0, C++17, repository-pinned Eigen/JSON and Boost 1.83 headers.
Production CMake requests Boost 1.86. ROS/colcon production builds remain
unvalidated. Both new tests are registered under BUILD_TESTING.

## Integrity and deployment

Incremental and cumulative patches are verified on fresh base archives with
byte comparisons of every cumulative delivered file. See patch_validation.log
and changed_files.json. git diff --check, archive CRC and SHA-256 manifest checks
pass. Five configuration selectors remain legacy; build selection remains
SIMULATION_LOCKSTEP=1 and QUADM/NMPC. Tests temporarily select the normal path.

The new mode is experimental, startup-selected, and uses untuned explicit seed
gains. The joint proof assumes constant admissible inertia, exact aerodynamic
cancellation and desired-rate derivative, and unsaturated continuous-time torque.
Filtered/sampled/coupled-aircraft robustness, actual inertia membership, actuator-
feasible tuning, full logger/ROS builds, normal-path SIL/HIL, runtime failure and
PX4 takeover behavior, and flight validation remain open.
