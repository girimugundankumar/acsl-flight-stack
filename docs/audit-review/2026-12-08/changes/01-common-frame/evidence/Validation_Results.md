# Common frame and initialization — validation results

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
Prepared: December 7, 2026 (America/New_York). No changes pushed to GitHub.

## Result

The common normal-flight path now applies one gravity-aligned control frame to position, velocity and orientation, preserves physical body rates, publishes coherent state snapshots, and gates activation on a captured fresh reference. QUADM, QRBP and X8 use this shared path. Controller-specific laws and gains were not modified.

The final patch was applied to a fresh archive of the base commit. All 24 applied source/documentation/test files matched the edited checkout byte for byte. Both full standalone validation runs passed **11,255 checks** each.

| Validation | Result | Scope |
|---|---|---|
| Patch applicability | PASS | `git apply --check`, then actual application to fresh base |
| Applied-file identity | PASS | All 24 files byte-identical to edited checkout |
| Whitespace validation | PASS | `git diff --check` |
| Production core | PASS, 11 suites / 11,152 checks | Actual ControlFrame, vehicle_states and FlightActivation code |
| Four-motor node adapters | PASS, 8 scenarios / 46 checks | Actual read_pix.cpp and control.cpp with test transport/controller |
| Eight-motor node adapters | PASS, 8 scenarios / 46 checks | Same shared node sources with eight-motor configuration |
| Configuration parser | PASS, 11 checks | Actual JSON configuration reader |
| AddressSanitizer + UndefinedBehaviorSanitizer | PASS, same 11,255 checks | Leak detection disabled; no reported ASan/UBSan findings |

Compiler: g++ (Debian 14.2.0). Dependencies use the repository-pinned Eigen commit `9df21dc8b4b576a7aa5c0094daa8d7e8b8be60f0` and JSON commit `960b763ecd144f156d05ec61f577b04107290137`.

## Coverage

- 156 initial heading/roll/pitch combinations, including headings from −180° through +180°; retained physical tilt and rates, matching quaternion/Euler output, and correctly signed roll feedback.
- 1,000 randomized frame and rigid-body invariants, including unchanged body velocity under a common world-frame rotation.
- Explicit world/startup-heading modes, automatic selection, supported NED/FRD/body velocity inputs, and unsupported-frame rejection.
- Stable capture, motion/noise limits, delayed/burst/duplicate/reordered samples, quaternion normalization and malformed inputs, estimator/frame changes before and after capture, and stale-state rejection.
- Coherent snapshots under 50,000 publications and two concurrent readers. This is a concurrency regression, not ThreadSanitizer or a formal race-freedom proof.
- Prearm heartbeat continuity, scheduled arming, idle and activation; missing/stale/invalid state; excessive timer gaps and late starts; latched abort without automatic restart or forced fault disarm; normal-completion disarm retries.
- Actual callback-to-snapshot-to-controller wiring, including invalidation during control computation and inhibition after moving away from the captured origin.
- Current, legacy, explicit-frame and invalid JSON configurations.

## Reproduce

From the patched repository with its pinned Eigen and JSON submodules available:

```bash
python3 src/acsl_flight/test/run_common_frame_tests.py --adapters
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_common_frame_tests.py --sanitize --adapters
```

Logs are included as `validation_plain.txt` and `validation_sanitized.txt`. The initial attempt with LeakSanitizer enabled could not start its leak inspection under this environment's ptrace constraints. The successful sanitized run disables leak detection only; it is not a memory-leak validation.

## Validation still required

ROS/colcon, CMake and the complete production dependency stack were not available here. A full ROS package build, actual platform/controller binary matrix, ROS/DDS behavior, PX4 command acceptance, and closed-loop SIL/HIL/flight were **not** validated. Adapter substitutes record controller inputs and publications; they do not execute MRAC_GEOMETRIC or other controller algorithms. Four/eight-motor adapter results therefore establish shared wiring coverage, not complete QUADM/QRBP/X8 flight qualification.

1. Build the actual flight configuration for each supported platform/controller. The checked-in selections remain `SIMULATION_LOCKSTEP=1` and QUADM/NMPC; use `SIMULATION_LOCKSTEP=0` and the intended controller for this normal-flight path.
2. Replay the deployed odometry stream and verify accepted frames, timestamp behavior, capture limits and reset handling. Local receipt age cannot establish the absence of a constant upstream transport delay without clock synchronization.
3. Confirm trajectory coordinates. In startup-heading mode horizontal routes follow the captured heading; routes aligned with incoming-world axes need world mode or explicit conversion. Absolute world waypoints require origin translation as well.
4. Verify PX4 offboard mode/arm acceptance and configured offboard-loss response. Faults stop command and heartbeat publication; they do not force an airborne disarm. No PX4 failsafe parameters were changed. See [PX4 offboard documentation](https://docs.px4.io/v1.15/en/flight_modes/offboard).
5. Exercise the normal odometry path in closed-loop SIL/HIL, separating initial-heading sweeps from large commanded yaw changes. Lockstep bypasses this path.
6. Check actual controller filter/reference/integrator initialization, requested versus realized wrench under saturation, restrained bench behavior, then controlled flight validation.

The separate MRAC feedforward discrepancy remains open. These results establish the common implementation correction, not resolution of every reported large-yaw flight failure.
