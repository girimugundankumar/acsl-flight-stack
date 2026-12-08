# Updated flight-stack yaw audit — YAW-05–08 revision

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
Prepared: December 7, 2026 (America/New_York). This update describes the cumulative common-frame and YAW-05/07/08 local patches; neither has been pushed.

This updates the focused yaw audit and preserves IDs YAW-01 through YAW-08. It does not replace or claim to reconcile the entire earlier Batch 7 audit inventory. “Implemented” below means code corrected and standalone regressions passed; production build and target validation remain pending.

| ID | Priority | Updated status | Evidence / remaining action |
|---|---|---|---|
| YAW-01 | Critical | Implemented; target validation pending | `include/read_pix/control_frame.hpp` now left-multiplies the measured body-to-world quaternion by the frozen world-to-control yaw quaternion. Heading/tilt sweeps and randomized invariants pass. |
| YAW-02 | Critical | Implemented; mission frame confirmation pending | The same Q transforms p−p0 and world velocity; BODY_FRD velocity is converted first. Body rates remain physical. `OdometryInitialization.control_frame` selects a documented common frame; trajectories are explicitly in control coordinates. Existing mission coordinates must be checked. |
| YAW-03 | High | Implemented; target validation pending | All Euler components derive from the corrected quaternion. Measured velocities and body rates are retained during acquisition; readiness is separate from numeric state. |
| YAW-04 | High | Shared acquisition/activation implemented; controller-specific initialization remains open | Continuous stable capture occurs once before arming. Freshness, stationarity, sample order, frame identity and estimator resets are checked. Activation uses a one-shot state machine. Individual controller filters, integrators, reference/adaptive states retain existing initialization; their warm-start consistency still requires review. |
| YAW-05 | High | Nominal feedforward/reference-derivative correction implemented; full adaptive validation open | Five geometric MRAC sources (QUADM, QRBP, X8 and QUADM variants) now use `omega.cross(J*omega) + J*omega_ref_dot`. The derivative filter output is used without adding a second transport term. Nominal rate-error dynamics and reference-model consistency are checked in actual controller source. Full adaptive matching/stability and target validation remain open. |
| YAW-06 | Design limitation | Retained by user choice; documented and regression-tested | The actual smooth weighted error is tested near and at 180° yaw and at each principal-axis half turn. No hybrid redesign or global recovery claim. Closed-loop near-antipodal behavior under saturation/adaptation remains unvalidated. |
| YAW-07 | High | Force-to-attitude defect corrected; downstream Euler limits remain | Four Euler-family sources now invert inertial/control-frame force using desired yaw only. Zero-force and underdetermined-pitch fallback are defined and desired tilt is initialized. Physical body-force log values are preserved. This does not correct Euler singularities or QUADM PID finite-angle torque inversion. |
| YAW-08 | Medium / latent | Implemented; actual update-method regression | Four sources now construct `Eigen::Quaterniond(q0,q1,q2,q3)`. Nontrivial quaternion tests exercise actual `update()`. This was not the reported geometric MRAC cause. |
| YAW-09 | High | Implemented; target concurrency validation pending | `vehicle_state_snapshot` is published/read under one mutex. The control node consumes a single snapshot. Legacy scalar setters invalidate readiness. Concurrent publication regression passes. |
| YAW-10 | High | Implemented; PX4 takeover validation pending | `FlightActivation` uses steady mission time, continuous prearm publication, health/readiness checks and no late restart. Faults stop actuator and heartbeat publication; normal completion retains disarm retries. Confirm actual PX4 mode/arm acceptance and offboard-loss response. |
| YAW-11 | High / validation | **Open deployment gate** | Full ROS build, actual controller/platform binaries, deployed stream replay and normal-path SIL/HIL/flight remain untested. Existing lockstep selection bypasses the corrected path. |
| YAW-12 | Medium / mission contract | Explicit contract implemented; mission migration pending | Startup-heading paths rotate with launch heading; world mode retains incoming horizontal axes. `trajectory_frame` currently accepts only `control`. No implicit absolute waypoint or external world-vector conversion is provided. |


| YAW-13 | High / proof consistency | Newly identified; open | The weighted error currently computes `(Q G - G Q^T)^vee`, with `Q=R_d^T R`, while torque and rate error are body components. For the standard weighted potential `tr[G(I-Q)]`, the body gradient is `(G Q - Q^T G)^vee`. They differ for unequal weights and general rotations. The intended potential/trivialization must be reconciled with the proof before changing the retained smooth error. |
| YAW-14 | High / related controller | Newly identified; open | QUADM BACKSTEPPING_GEOMETRIC retains an extra-inertia/negative-acceleration feedforward expression using `omega_d_dot_in_K`. Its separate virtual-control derivative and adaptive formulation need a dedicated derivation; the geometric MRAC patch was not copied into it. |

### Evidence for the newly identified weighted-error concern

Use `G=diag(2,2.4,3.5)`, `Q=Rz(1.2) Ry(-0.3) Rx(0.4)` and body perturbation
`w=(0.2,-0.7,0.5)`. For `Q(t)=Q exp(t hat(w))`, a centered difference of
`V(Q)=tr[G(I-Q)]` gives `dV/dt=2.7725549907`; the body-gradient dot product gives
`2.7725549905`, whereas the existing error dot w gives `2.1916822778`.
This is a concrete gradient/frame mismatch relative to that potential, not a
claim that every possible alternative proof is invalid. Pure-yaw checks alone
miss it. See each geometric controller's `compute_rotational_control()`.

The backstepping evidence is in
`src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp`,
inside `compute_rotational_control()`. Its source is unchanged by this revision.

## Additional observations retained from the review

- Motor clipping can change the realized roll/pitch/yaw/total-thrust balance during large yaw maneuvers. Log requested and realized wrench; assess allocation priorities and adaptation/anti-windup against applied commands.
- Trajectory heading transitions from a stored yaw to velocity-direction yaw may produce an onset transient. Smooth/govern heading with consistent derivatives where required.
- Euler PID finite-angle dynamics require the appropriate Euler/body-rate Jacobian treatment or a body-rate/geometric formulation.
- Match the students' deployed revision, localization configuration, flight logs and actual controller selection to the reviewed source before assigning the recorded failure to one cause.

## Closure evidence and next order

The supplied cumulative package includes the earlier common normal-flight correction and this controller revision. See `Validation_Yaw_05_08.md` for actual run outcomes, commands, test substitutions and remaining target checks. The test suite compiles the actual nine affected controller sources with real gains and polynomial trajectories, while substituting logging only; it does not integrate the complete adaptive closed loop.

Next: reconcile weighted attitude-error conventions and adaptive matching with the intended proof; derive the separate backstepping correction; complete normal-flight ROS/PX4 builds and replay/bench checks; then validate heading and commanded-yaw sweeps in closed-loop SIL/HIL and controlled flight. Preserve the distinction between initial absolute heading and actual relative attitude error. Retune only after structural corrections.

## Source map in the supplied patch

- Frame policy, validation and capture: `src/acsl_flight/include/read_pix/control_frame.hpp`
- Actual PX4 callback: `src/acsl_flight/src/read_pix/read_pix.cpp`
- Coherent state: `src/acsl_flight/include/vehicle_class/vehicle_class.hpp` and corresponding `.cpp`
- Activation policy: `src/acsl_flight/include/control/flight_activation.hpp`
- Actual control/publication path: `src/acsl_flight/src/control/control.cpp`
- Configuration: `src/acsl_flight/src/flight_params/flight_params.cpp` and `params/flight_params/flight_main_params.json`
- Frame/deployment contract: `docs/Common-Frame-Initialization.md`
- Executable regression entry point: `src/acsl_flight/test/run_common_frame_tests.py`

### Added in the YAW-05–08 revision

- Shared force inversion and rigid-body feedforward: `src/acsl_flight/include/utils/flightstack_helpers/attitude_commands.hpp`
- Exact nine-controller coverage and derivations: `docs/Yaw-05-08-Corrections.md`
- Mathematical regression: `src/acsl_flight/test/test_attitude_commands.cpp`
- Actual controller regression runner and cases: `src/acsl_flight/test/run_yaw_controller_tests.py`, `src/acsl_flight/test/test_controller_yaw.cpp`
