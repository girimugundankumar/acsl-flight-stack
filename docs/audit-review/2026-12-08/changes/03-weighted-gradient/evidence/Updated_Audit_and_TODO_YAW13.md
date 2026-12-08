# Updated flight-stack yaw audit — YAW-13 revision

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
Prepared: December 7, 2026 (America/New_York). This update describes the cumulative common-frame, YAW-05/07/08 and YAW-13 local corrections. Nothing has been pushed.

This updates the focused yaw audit and preserves IDs YAW-01 through YAW-08. It does not replace or claim to reconcile the entire earlier Batch 7 audit inventory. “Implemented” below means code corrected and standalone regressions passed; production build and target validation remain pending.

| ID | Priority | Updated status | Evidence / remaining action |
|---|---|---|---|
| YAW-01 | Critical | Implemented; target validation pending | `include/read_pix/control_frame.hpp` now left-multiplies the measured body-to-world quaternion by the frozen world-to-control yaw quaternion. Heading/tilt sweeps and randomized invariants pass. |
| YAW-02 | Critical | Implemented; mission frame confirmation pending | The same Q transforms p−p0 and world velocity; BODY_FRD velocity is converted first. Body rates remain physical. `OdometryInitialization.control_frame` selects a documented common frame; trajectories are explicitly in control coordinates. Existing mission coordinates must be checked. |
| YAW-03 | High | Implemented; target validation pending | All Euler components derive from the corrected quaternion. Measured velocities and body rates are retained during acquisition; readiness is separate from numeric state. |
| YAW-04 | High | Shared acquisition/activation implemented; controller-specific initialization remains open | Continuous stable capture occurs once before arming. Freshness, stationarity, sample order, frame identity and estimator resets are checked. Activation uses a one-shot state machine. Individual controller filters, integrators, reference/adaptive states retain existing initialization; their warm-start consistency still requires review. |
| YAW-05 | High | Nominal feedforward/reference-derivative correction implemented; full adaptive validation open | Five geometric MRAC sources (QUADM, QRBP, X8 and QUADM variants) now use `omega.cross(J*omega) + J*omega_ref_dot`. The derivative filter output is used without adding a second transport term. Nominal rate-error dynamics and reference-model consistency are checked in actual controller source. Full adaptive matching/stability and target validation remain open. |
| YAW-06 | Open design task | Explicitly added to the active to-do list | The current smooth law retains principal-axis half-turn equilibria. Define the required recovery envelope, select/justify a large-error strategy and validate switching/reference/adaptive behavior. Static regressions document the limitation; they do not close this task. Prioritize it after the YAW-13/MRAC foundation work. |
| YAW-07 | High | Force-to-attitude defect corrected; downstream Euler limits remain | Four Euler-family sources now invert inertial/control-frame force using desired yaw only. Zero-force and underdetermined-pitch fallback are defined and desired tilt is initialized. Physical body-force log values are preserved. This does not correct Euler singularities or QUADM PID finite-angle torque inversion. |
| YAW-08 | Medium / latent | Implemented; actual update-method regression | Four sources now construct `Eigen::Quaterniond(q0,q1,q2,q3)`. Nontrivial quaternion tests exercise actual `update()`. This was not the reported geometric MRAC cause. |
| YAW-09 | High | Implemented; target concurrency validation pending | `vehicle_state_snapshot` is published/read under one mutex. The control node consumes a single snapshot. Legacy scalar setters invalidate readiness. Concurrent publication regression passes. |
| YAW-10 | High | Implemented; PX4 takeover validation pending | `FlightActivation` uses steady mission time, continuous prearm publication, health/readiness checks and no late restart. Faults stop actuator and heartbeat publication; normal completion retains disarm retries. Confirm actual PX4 mode/arm acceptance and offboard-loss response. |
| YAW-11 | High / validation | **Open deployment gate** | Full ROS build, actual controller/platform binaries, deployed stream replay and normal-path SIL/HIL/flight remain untested. Existing lockstep selection bypasses the corrected path. |
| YAW-12 | Medium / mission contract | Explicit contract implemented; mission migration pending | Startup-heading paths rotate with launch heading; world mode retains incoming horizontal axes. `trajectory_frame` currently accepts only `control`. No implicit absolute waypoint or external world-vector conversion is provided. |
| YAW-13 | High / frame consistency | Implemented; gradient identity and ideal nominal proof established | All five geometric MRAC implementations now use `(G Q - Q^T G)^vee`, preserving normalization and gains. Potential-derivative, transport, energy and actual-controller regressions verify the correction. The documented nominal sublevel-set proof assumes exact cancellation, matched reference and no saturation/additional torque. Full adaptive consistency remains under YAW-05; deployment validation remains under YAW-11. |
| YAW-14 | High / related controller | Newly identified; open | QUADM BACKSTEPPING_GEOMETRIC retains an extra-inertia/negative-acceleration feedforward expression using `omega_d_dot_in_K`. Its separate virtual-control derivative and adaptive formulation need a dedicated derivation; the geometric MRAC patch was not copied into it. |

### YAW-13 closure evidence

Use `G=diag(2,2.4,3.5)`, `Q=Rz(1.2) Ry(-0.3) Rx(0.4)` and body perturbation
`w=(0.2,-0.7,0.5)`. For `Q(t)=Q exp(t hat(w))`, a centered difference of
`V(Q)=tr[G(I-Q)]` gives `dV/dt=2.7725549907`; the body-gradient dot product gives
`2.7725549905`, whereas the existing error dot w gives `2.1916822778`.
The corrected body-gradient expression matches the potential derivative. The
old vector is related by `g_body = Q^T g_old`. Pure-yaw checks alone miss this
frame mismatch. Each affected `compute_rotational_control()` now calls the
shared body-gradient helper. A negative-control test deliberately restores the
old formula in a temporary helper and verifies that the independent derivative
test rejects it.

The backstepping evidence is in
`src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp`,
inside `compute_rotational_control()`. Its source is unchanged by this revision.

## Additional observations retained from the review

- Motor clipping can change the realized roll/pitch/yaw/total-thrust balance during large yaw maneuvers. Log requested and realized wrench; assess allocation priorities and adaptation/anti-windup against applied commands.
- Trajectory heading transitions from a stored yaw to velocity-direction yaw may produce an onset transient. Smooth/govern heading with consistent derivatives where required.
- Euler PID finite-angle dynamics require the appropriate Euler/body-rate Jacobian treatment or a body-rate/geometric formulation.
- Match the students' deployed revision, localization configuration, flight logs and actual controller selection to the reviewed source before assigning the recorded failure to one cause.

## Closure evidence and next order

This cumulative package preserves the preceding fixes and adds YAW-13. See
`Validation_YAW13.md` for completed checks and boundaries, and
`Derivation_YAW13.md` for the frame derivation, nonzero-reference-lag energy
identity and precisely scoped nominal invariant-region result. YAW-13's frame
correction is established; this is not a stability certification of the complete
filtered, adaptive, saturating aircraft controller.

Next: complete the rotational MRAC matching/Lyapunov reconciliation under
YAW-05; address controller activation states under YAW-04; work on the explicitly
queued YAW-06 large-error strategy. YAW-14 and remaining Euler/integration work
stay open. The priority rationale and acceptance criteria follow below.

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

## Active to-do list


- [x] **YAW-13 — body-coordinate weighted attitude gradient:** derive the correct
  potential gradient and nominal energy identity; correct all five geometric
  MRAC implementations; add coupled-rotation and normalization regressions.
- [ ] **YAW-05 remaining — complete adaptive rotational consistency:** identify
  the intended matching equations and Lyapunov function; reconcile attitude
  error, reference lag, input map, adaptive signal, robustification and projection.
  Verify nominal and adaptive closed-loop behavior with actual limits.
- [ ] **YAW-04 remaining — controller activation states:** initialize filters,
  integrators, reference models and adaptive states consistently; test activation
  with tilted attitudes, nonzero rates and reference offsets.
- [ ] **YAW-06 — large-attitude-error strategy:** added explicitly to the active
  to-do list at the user's request. It follows YAW-13 and the MRAC foundation
  analysis; it is not closed by documentation of the existing limitation.
- [ ] **YAW-14 — separate backstepping feedforward:** derive its virtual-control
  derivative, frames, cancellation and adaptive matching before changing torque.
- [ ] **YAW-07 remaining — downstream Euler dynamics:** correct or delimit
  finite-angle torque inversion, singularities and feasible thrust-direction
  handling. Force-to-attitude construction and quaternion assignment are already
  corrected; those fixes do not remove all Euler-control limitations.
- [ ] **YAW-10/11/12 — integration/deployment:** confirm mission frame and build
  selections; perform production ROS/PX4 builds, stream replay, command-acceptance
  and takeover tests, bench checks, normal-path SIL/HIL and controlled flight.

## YAW-06 acceptance criteria

1. State the required recovery domain: commanded large yaw maneuvers, arbitrary
   initial yaw error, or general attitude recovery; account for positive-thrust
   and actuator constraints. Preserve the distinction from absolute launch heading.
2. Select and justify a strategy. A reference governor addresses command
   feasibility; a hybrid attitude design may address undesired equilibria. Do not
   claim the former establishes arbitrary-state recovery, or that quaternions
   alone solve the topology issue.
3. Establish switching/hysteresis, noise behavior, continuity of feasible commands
   and consistency with reference/adaptive states. Provide the corresponding
   stability argument and operating assumptions before calling the design closed.
4. Test exact and near principal-axis half turns, nonprincipal combined rotations,
   both yaw directions, wrap crossings, sensor noise and saturation. Separate
   mathematical tests from actual closed-loop SIL/HIL and flight evidence.

## Why YAW-13 comes first

YAW-13 corrects a frame inconsistency for general coupled rotations. A large-error
strategy built on that inconsistent feedback would inherit the defect. YAW-06 is
therefore queued as genuine design work after establishing the rotational
foundation, rather than being dropped or treated as permanently accepted.
