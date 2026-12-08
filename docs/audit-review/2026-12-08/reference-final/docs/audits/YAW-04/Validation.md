# YAW-04 validation record

Date: December 8, 2026. Repository: `andrealaffly/ACSL-flightstack-winged`.

Source baseline: local delivery commit
`bf4f529a7ba2374c07ba2af94564676c099db2e1` (cumulative FS-006 changes), on
upstream `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. The package provenance
records the final commit/tree IDs and per-file before/after SHA-256 hashes.

## Environment and scope

Host compiler: GCC 14.2.0, C++17. Boost headers: 1.86.0. Repository Eigen and
JSON submodules remain pinned at `9df21dc8b4b576a7aa5c0094daa8d7e8b8be60f0`
and `960b763ecd144f156d05ec61f577b04107290137`, respectively.

Controller tests compile actual production controller, trajectory and
Lyapunov-solver sources. Logging is replaced by no-op methods and private
members are exposed in temporary test headers. Node-adapter tests compile the
actual normal control/odometry sources with test transport and controller
stubs. These are host tests, not a ROS/PX4 build or middleware test.

The test runner declares a **test-only** 10% entrywise inertia-uncertainty bound
in temporary copies of direct-MRAC gain files. Delivered flight files retain
their unset uncertainty declarations and require the user's justified values.
This is an inertia bound, not a thrust percentage.

## Results

| Test | Coverage | Result |
| --- | --- | --- |
| Startup, normal trajectory | All 12 controllers; 5 direct/legacy repeats | 17 cases, 739 checks passed |
| FS-006 integration regression | All 12 controllers; 5 direct/legacy repeats | 17 cases, 446 checks passed |
| Startup, lockstep trajectory | QRBP PID_OMEGA; QUADM backstepping, geometric MRAC direct/legacy, NMPC, hybrid NMPC, PID | 7 cases, 287 checks passed |
| Frame/snapshot/activation | Existing common-frame suite | 11 suites, 11,152 checks passed |
| Actual normal-node adapters | 4- and 8-motor selections | 24 scenarios, 124 checks passed |
| Actual JSON configuration reader | Existing reader cases | 11 checks passed |
| Negative control | Disable startup seeding in actual QUADM PID | Expected failure at initial angle-filter equilibrium assertion |
| UBSan startup | QUADM geometric MRAC direct/legacy and PID | 3 cases, 127 checks passed |
| Previous yaw regression | All 9 covered controller paths | 9 cases, 17,579 checks passed |
| Attitude-command, leakage and direct-MRAC math | Existing standalone suites | 18,508 + 13,000 + 9,290 checks passed |

Startup cases use deliberately poisoned construction storage, nonzero measured
position/velocity, tilted attitude and nonzero angular velocity. They cover
multiple updates before first control, latest-sample reference seeding, actual
first-force equilibrium, filter-cascade ordering, retention of yaw commands,
lossless state packing, no later reference reseeding, repeated finite control,
new-instance restart, invalid quaternion rejection, time-reversal rejection,
and singular-filter/fault latching. Lockstep cases additionally inject nonzero
yaw rate and yaw acceleration.

The node tests preserve the 5/10-second default sequence, also exercise
7.5/12-second configuration, verify retained frame capture, recover from early
invalid/missing samples during settling, and reject publication after a
controller initialization exception. Existing stale/reset/late-start and
terminal-state cases remain covered. Raw Vicon packet parsing and actual sensor
filter convergence are not simulated by these node tests.

The analytic FS-006 filter test now explicitly perturbs its trial state:
correctly seeded equilibrium would otherwise make the integration-order test
trivial. The convergence thresholds and the production RHS checks are retained.

## Reproduction commands

Run from the repository root after initializing its submodules. Substitute the
local Boost include directory, or omit `--boost-include` if Boost is installed.

```bash
python3 src/acsl_flight/test/run_integration_tests.py --boost-include /path/to/boost_1_86_0 --suite initialization
python3 src/acsl_flight/test/run_integration_tests.py --boost-include /path/to/boost_1_86_0
python3 src/acsl_flight/test/run_integration_tests.py --boost-include /path/to/boost_1_86_0 --suite initialization --trajectory-mode lockstep --only quadm/control_algorithms/NMPC,quadm/control_algorithms/PID,quadm/control_algorithms/BACKSTEPPING,quadm/control_algorithms/MRAC_GEOMETRIC/MRAC,qrbp/control_algorithms/PID_OMEGA
python3 src/acsl_flight/test/run_common_frame_tests.py --adapters
python3 src/acsl_flight/test/run_integration_tests.py --boost-include /path/to/boost_1_86_0 --suite initialization --sanitize --only quadm/control_algorithms/PID,quadm/control_algorithms/MRAC_GEOMETRIC/MRAC
python3 src/acsl_flight/test/run_yaw_controller_tests.py --boost-include /path/to/boost_1_86_0
```

The following command must exit nonzero and report the named initialization
assertion, rather than a build failure:

```bash
python3 src/acsl_flight/test/run_integration_tests.py --boost-include /path/to/boost_1_86_0 --suite initialization --negative-initialization --only quadm/control_algorithms/PID
```

### Execution record

Raw logs accompany the ZIP. The initial normal and lockstep batches stopped
at an NMPC array-initializer compilation error introduced during this change.
The array initialization was corrected and the affected/unexecuted paths were
then compiled and run successfully. Successful earlier controller paths were
not affected by that fix. The final coverage totals above combine those runs;
they do not label the interrupted initial batch as a successful process exit.

The normal initialization and integration continuation commands used
`--only quadm/control_algorithms/NMPC,quadm/control_algorithms/PID,x8/`.
The lockstep continuation used
`--only quadm/control_algorithms/NMPC,quadm/control_algorithms/PID`.
Other flags were unchanged. An earlier integration smoke test exposed a now-
trivial equilibrium test case; the explicit trial-state perturbation above
restored its intended analytic convergence check.

## Remaining validation

- Production ROS/PX4 builds and deployment on the selected companion hardware.
- Target initialization/callback timing and stack/memory measurements.
- Normal-path SIL/HIL and physical startup transients with recorded Vicon/PX4 data.
- PX4 mode/arm acknowledgements and observed offboard-loss behavior.
- End-to-end lockstep service behavior; the changed exception handler is source-reviewed, while the controller/trajectory path is host-tested.

No claim is made of closed-loop flight stability, full filter-design consistency,
large-angle recovery, all malformed packet handling, or actuator feasibility.
YAW-04 is implemented and host-tested, with target validation pending.
