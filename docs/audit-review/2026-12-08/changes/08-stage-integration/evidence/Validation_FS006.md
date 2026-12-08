# FS-006 validation record

**Date:** December 8, 2026. **Repository:** `andrealaffly/ACSL-flightstack-winged`.
Source base `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`, plus the exact previously
delivered diagonal direct-MRAC patch, then this correction.

## Outcome

| Check | Result |
|---|---|
| Normal trajectory path: all current controller implementations | PASS: 12 implementations / 17 cases including five legacy-mode repeats |
| Existing yaw actual-controller suite | PASS: 9 implementations / 17,579 assertions |
| Attitude-command math | PASS: 18,508 assertions |
| Signed adaptive update math | PASS: 13,000 assertions |
| Direct MRAC matching/Lyapunov/integration math | PASS: 9,290 assertions |
| Lockstep trajectory compilation/execution | PASS: NMPC and NMPC_HYBRID |
| Undefined-behavior sanitizer | PASS: QUADM PID, QUADM geometric MRAC direct/legacy, NMPC_HYBRID |
| Deliberately restored cached RHS | EXPECTED FAILURE: stale-derivative poisoning regression rejects it |
| Incremental patch application and byte comparison | PASS: 34 files |
| Cumulative patch application and byte comparison | PASS: 88 files |
| Whitespace/error scan | `git diff --check` passed |
| Production ROS/PX4 build; target timing/stack; SIL/HIL/flight | NOT PERFORMED |

The negative-control command returned exit code 1 because a runtime regression
failed as intended, not because of a compilation failure. Its exact diagnostic was
`RHS recomputed after poisoning cached derivatives`.

## Test model and independence

The runners compile the actual production controller implementation, gain readers,
reference/trajectory code, filters, projection operators and adaptive laws. A
private temporary header exposes class-private members, and a no-op logger replaces
the logging backend. No ROS/PX4 middleware is exercised. Temporary gain files set
a 10% inertia uncertainty declaration for direct-mode test initialization; delivered
flight gain files retain their original unset declarations.

The integration checks include:

- Changing the supplied RK stage changes the first filter derivative by the
  independently known `A * delta_state` amount.
- Poisoning cached derivative matrices with NaNs does not affect a recomputed RHS.
- Calling stages in a different order preserves repeatability and leaves committed
  packed/member state, command and held sample time unchanged.
- Independent analytic matrix-exponential solutions of the first filter, with its
  forcing/other states held, verify convergence order. RK4 error ratios were about
  17.66 then 16.86 on step halving; Cash–Karp ratios were about 33.67 then 32.09.
- The QUADM PID second-filter forcing changes with the current stage's first-filter
  rate output, detecting the adjacent FS-007 ordering defect.
- Standalone NMPC's integral matches the exact constant-RHS increment.
- Invalid nonfinite/nonpositive steps are rejected before run-side state mutation.
- Oversized state/derivative blocks are rejected before invalid access or silent
  truncation; packed sizes agree in all twelve current controller paths.
- Actual update/run sequences remain finite for the stated short numerical cases.
- Hybrid stage calls do not change reset counts or optimizer solve timestamps.
- Direct geometric stage calls leave independent rotational state unchanged;
  existing yaw tests confirm once-per-run direct-reference advancement.

These tests establish the local numerical behavior of the specified sampled
implementation. They do not claim closed-loop recovery, aerodynamic robustness,
full-system convergence order, parameter invariance at finite step, or flight readiness.

## Reproduction

Host compiler: GCC 14.2.0, C++17, `-O0`; Boost headers 1.86.0. Eigen and JSON use
the repository's pinned submodule commits (recorded in `Validation_Record.json`).
From the repository root, with `BOOST_HEADERS` set to the directory containing
`boost/` (omit the option if Boost is installed system-wide):

```bash
python3 src/acsl_flight/test/run_integration_tests.py --boost-include "$BOOST_HEADERS"
python3 src/acsl_flight/test/run_yaw_controller_tests.py --boost-include "$BOOST_HEADERS"
python3 src/acsl_flight/test/run_integration_tests.py --boost-include "$BOOST_HEADERS" --only NMPC --trajectory-mode lockstep
python3 src/acsl_flight/test/run_integration_tests.py --boost-include "$BOOST_HEADERS" --only quadm/control_algorithms/PID --sanitize
python3 src/acsl_flight/test/run_integration_tests.py --boost-include "$BOOST_HEADERS" --only quadm/control_algorithms/MRAC_GEOMETRIC/ --sanitize
python3 src/acsl_flight/test/run_integration_tests.py --boost-include "$BOOST_HEADERS" --only NMPC_HYBRID --sanitize
```

This final command is intentionally expected to fail:

```bash
python3 src/acsl_flight/test/run_integration_tests.py --boost-include "$BOOST_HEADERS" --only quadm/control_algorithms/PID --negative-cache
```

## Remaining work

Measure target callback time and stack use, including repeated RHS calculations
and temporary member snapshots. Complete the production build and actual
middleware/service validation. FS-025 timing policy, FS-026 filter design and
initialization, FS-028 sampled parameter bounds, YAW-04 activation, YAW-06
large-error recovery and YAW-14 backstepping derivation retain their own remaining
requirements. Numerical integration tests do not close those findings.

The older QRBP PID/MRAC_PID source files are absent from this base. No repair of
those historical implementations is claimed. No gain retuning or new saturation
control design was performed. The three older saturation-gate document passages
and the working to-do were aligned with the user's unsaturated design scope;
historical failed stress-test results were retained as failures.
