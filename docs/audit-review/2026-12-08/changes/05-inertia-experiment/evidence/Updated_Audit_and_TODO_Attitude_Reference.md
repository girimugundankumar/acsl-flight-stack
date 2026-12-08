# Updated flight-stack yaw audit — Attitude-aware reference revision

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
Prepared: December 7, 2026 (America/New_York). This update retains the preceding corrections and adds a selectable experimental attitude-aware reference with physical-inertia adaptation. Nothing has been pushed.

This updates the focused yaw audit and preserves IDs YAW-01 through YAW-08. It does not replace or claim to reconcile the entire earlier Batch 7 audit inventory. “Implemented” below means code corrected and standalone regressions passed; production build and target validation remain pending.

| ID | Priority | Updated status | Evidence / remaining action |
|---|---|---|---|
| YAW-01 | Critical | Implemented; target validation pending | `include/read_pix/control_frame.hpp` now left-multiplies the measured body-to-world quaternion by the frozen world-to-control yaw quaternion. Heading/tilt sweeps and randomized invariants pass. |
| YAW-02 | Critical | Implemented; mission frame confirmation pending | The same Q transforms p−p0 and world velocity; BODY_FRD velocity is converted first. Body rates remain physical. `OdometryInitialization.control_frame` selects a documented common frame; trajectories are explicitly in control coordinates. Existing mission coordinates must be checked. |
| YAW-03 | High | Implemented; target validation pending | All Euler components derive from the corrected quaternion. Measured velocities and body rates are retained during acquisition; readiness is separate from numeric state. |
| YAW-04 | High | Shared acquisition/activation implemented; controller-specific initialization remains open | Continuous stable capture occurs once before arming. Freshness, stationarity, sample order, frame identity and estimator resets are checked. Activation uses a one-shot state machine. The new design warm-starts its rotational reference at measured body rate and its relative inertia estimate at zero. Desired-command filters, outer-loop states and legacy rotational initialization still require review. |
| YAW-05 | High | Experimental physical-inertia design implemented and conditionally justified; legacy structural gaps remain | Five geometric MRAC sources (QUADM, QRBP, X8 and QUADM variants) now use `omega.cross(J*omega) + J*omega_ref_dot`. The derivative filter output is used without adding a second transport term. Nominal rate-error dynamics and reference-model consistency are checked in actual controller source. Section 6 reconciliation identifies a rate/attitude matching conflict, inadmissible ideal baseline block, projection metric gap and incomplete inertia regressors. Negative Theta leakage is corrected in all five geometric rotational loops. The new selectable design has full symmetric-inertia matching and a joint rotational Lyapunov inequality under stated assumptions. Legacy matching gaps, residual/saturation analysis and target validation remain open. |
| YAW-06 | Open design task | Explicitly added to the active to-do list | The current smooth law retains principal-axis half-turn equilibria. Define the required recovery envelope, select/justify a large-error strategy and validate switching/reference/adaptive behavior. Static regressions document the limitation; they do not close this task. Prioritize it after the YAW-13/MRAC foundation work. |
| YAW-07 | High | Force-to-attitude defect corrected; downstream Euler limits remain | Four Euler-family sources now invert inertial/control-frame force using desired yaw only. Zero-force and underdetermined-pitch fallback are defined and desired tilt is initialized. Physical body-force log values are preserved. This does not correct Euler singularities or QUADM PID finite-angle torque inversion. |
| YAW-08 | Medium / latent | Implemented; actual update-method regression | Four sources now construct `Eigen::Quaterniond(q0,q1,q2,q3)`. Nontrivial quaternion tests exercise actual `update()`. This was not the reported geometric MRAC cause. |
| YAW-09 | High | Implemented; target concurrency validation pending | `vehicle_state_snapshot` is published/read under one mutex. The control node consumes a single snapshot. Legacy scalar setters invalidate readiness. Concurrent publication regression passes. |
| YAW-10 | High | Implemented; PX4 takeover validation pending | `FlightActivation` uses steady mission time, continuous prearm publication, health/readiness checks and no late restart. Faults stop actuator and heartbeat publication; normal completion retains disarm retries. Confirm actual PX4 mode/arm acceptance and offboard-loss response. |
| YAW-11 | High / validation | **Open deployment gate** | Full ROS build, actual controller/platform binaries, deployed stream replay and normal-path SIL/HIL/flight remain untested. Existing lockstep selection bypasses the corrected path. |
| YAW-12 | Medium / mission contract | Explicit contract implemented; mission migration pending | Startup-heading paths rotate with launch heading; world mode retains incoming horizontal axes. `trajectory_frame` currently accepts only `control`. No implicit absolute waypoint or external world-vector conversion is provided. |
| YAW-13 | High / frame consistency | Implemented; gradient identity and ideal nominal proof established | All five geometric MRAC implementations now use `(G Q - Q^T G)^vee`, preserving normalization and gains. Potential-derivative, transport, energy and actual-controller regressions verify the correction. The documented nominal sublevel-set proof assumes exact cancellation, matched reference and no saturation/additional torque. Full adaptive consistency remains under YAW-05; deployment validation remains under YAW-11. |
| YAW-14 | High / related controller | Newly identified; open | QUADM BACKSTEPPING_GEOMETRIC retains an extra-inertia/negative-acceleration feedforward expression using `omega_d_dot_in_K`. Its separate virtual-control derivative and adaptive formulation need a dedicated derivation; the geometric MRAC patch was not copied into it. |

## Current revision: specific closure boundaries

| Item | Experimental attitude_reference_inertia_v1 | Legacy mode / remaining work |
|---|---|---|
| Attitude objective | Included in the reference and coupled torque law | The old rate-only reference remains as previously audited. |
| Joint stability argument | Rotational Lyapunov inequality and a constant-reference invariant-sublevel convergence result derived | Not a general robust, saturated, sampled full-aircraft proof. |
| Adaptive matching | Six physical parameters represent full symmetric constant inertia | Old Kx/Kr/Theta matching and the identity baseline-block problem are unchanged. |
| Projection | Scalar-gain six-vector projection; physically interpretable inertia set; discrete outer-ball enforcement | Old stacked-matrix weighted-metric issue remains in legacy mode. Actual inertia must be shown to fit the new inner set. |
| Reference initialization | New reference starts at the measured rate; no old reference integral imported | Other filter/reference/outer-loop initialization remains open. |
| Integration | New states use stage-dependent RK4; actual update/run cycles tested | Existing outer-loop integrator behavior unchanged; target timing remains unvalidated. |
| Platforms | Selectable in QUADM standard/2L/NA_EBCI, QRBP and X8 geometric controllers | Checked-in selections stay legacy; no flight rollout. |
| Logging | Mode, six inertia parameters and two projection flags added consistently | Production logger build and runtime decoding still need target checks. |
| YAW-06 | Exact half-turn equilibrium retained and tested | Open design task; no hybrid/global-recovery claim. |
| Other e-modification callers | No additional migrations in this batch | 13 positive-Gamma legacy call sites remain queued for sign review and nonzero-state tests. |

See `Attitude_Reference_Design.md` for the exact equations, proof assumptions,
selection/configuration contract, relative-inertia parameter definition and
residual terms. See `Validation_Attitude_Reference.md` for the executed tests.
The new design is a deliberate replacement parameterization, not a small patch
that makes the manuscript's original construction correct. The supplied paper
has not been edited.

The primary next validation steps are identification of the inertia envelope,
actuator-feasible tuning, derivative-filter and aerodynamic-residual assessment,
normal-path SIL/HIL and controlled fault/takeover checks. Correcting the remaining
outer-loop leakage callers is an independent coding task before promotion.
Nothing has been pushed to GitHub. This focused YAW audit still does not claim
to reconcile the separate full Batch 7 audit inventory.

## Active to-do list



- [x] **YAW-13 — body-coordinate weighted attitude gradient:** derive the correct
  potential gradient and nominal energy identity; correct all five geometric
  MRAC implementations; add coupled-rotation and normalization regressions.
- [x] **YAW-05a — rotational e-modification sign:** separate gradient sign from
  leakage in all five geometric rotational loops; verify nonzero adaptive states.
- [x] **YAW-05b — Section 6 reconciliation:** identify the supplied paper's
  intended matching equations and document the rate/attitude conflict, excluded
  identity baseline parameter and weighted-projection counterexample. This is
  completion of the diagnosis, not closure of the controller-design defects.
- [x] **YAW-05c candidate — attitude-aware reference and physical matching:**
  implement selectable `attitude_reference_inertia_v1` in all five geometric
  controllers, with a joint Lyapunov inequality, complete symmetric-inertia
  regressor, admissible relative-inertia vector projection and new-state warm start.
  See `Attitude-Reference-MRAC.md`. This is a new experimental parameterization;
  the legacy mode's structural defects have not been reclassified as fixed.
- [ ] **YAW-05c validation/promotion:** identify the actual inertia envelope;
  tune the new gains and validate aerodynamic residuals, filters, sampled operation,
  applied wrench and actuator saturation; complete the coupled outer-loop analysis
  and target SIL/HIL before deciding whether to replace the legacy selection.
  The proved nominal rotational sublevel result is not a full aircraft guarantee.
- [ ] **YAW-05d — remaining e-modification callers:** correct and test positive-
  Gamma, subtractive-parameter calls in outer loops and other controller families;
  the old shared helper remains in use outside the five corrected inner loops.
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
