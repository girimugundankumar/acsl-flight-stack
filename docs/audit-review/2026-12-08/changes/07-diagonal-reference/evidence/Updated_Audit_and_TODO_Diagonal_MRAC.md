# Updated yaw audit — Diagonal direct-MRAC reference

Repository: `andrealaffly/ACSL-flightstack-winged`. Base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. December 8, 2026.
No GitHub push. This focused YAW inventory preserves previous frame,
initialization, feedforward, quaternion, gradient and leakage corrections; it
does not replace the separate full Batch 7 documentation inventory.

The current revision retains direct controller-gain adaptation and adds diagonal
reference rates with an offline entrywise uncertainty consistency check. As
requested, percentages are left unset for preflight configuration. No online
inertia identification is introduced. “Implemented” is source/test status, not
flight certification.

| ID | Priority | Updated status | Evidence / remaining action |
|---|---|---|---|
| YAW-01 | Critical | Implemented; target validation pending | `include/read_pix/control_frame.hpp` now left-multiplies the measured body-to-world quaternion by the frozen world-to-control yaw quaternion. Heading/tilt sweeps and randomized invariants pass. |
| YAW-02 | Critical | Implemented; mission frame confirmation pending | The same Q transforms p−p0 and world velocity; BODY_FRD velocity is converted first. Body rates remain physical. `OdometryInitialization.control_frame` selects a documented common frame; trajectories are explicitly in control coordinates. Existing mission coordinates must be checked. |
| YAW-03 | High | Implemented; target validation pending | All Euler components derive from the corrected quaternion. Measured velocities and body rates are retained during acquisition; readiness is separate from numeric state. |
| YAW-04 | High | Shared acquisition/activation implemented; controller-specific initialization remains open | Stable prearm capture, freshness/reset checks and one-shot activation retained. New direct reference starts at measured body rate; independent gain offsets start at zero. Desired-command filters, outer-loop states, reactivation and legacy initialization still need review. |
| YAW-05 | High | Direct diagonal-reference MRAC implemented; uncertainty declaration and saturation validation remain open | Independent Kx/Kr/Theta gains retained. D has three positive rates; nominal Kx=-D J0. Entrywise percentage and absolute tolerances feed shared offline/initialization checks for SPD inertia, damping and inertia-induced gain bounds. Flight percentages remain unset. The QUADM torque-box stress test loses tracking with D=diag(35,30,5.5); actuator-feasible tuning and saturation treatment are deployment blockers. Legacy matching defects persist if legacy is selected. |
| YAW-06 | Open design task | Explicitly added to the active to-do list | The current smooth law retains principal-axis half-turn equilibria. Define the required recovery envelope, select/justify a large-error strategy and validate switching/reference/adaptive behavior. Static regressions document the limitation; they do not close this task. Prioritize it after the YAW-13/MRAC foundation work. |
| YAW-07 | High | Force-to-attitude defect corrected; downstream Euler limits remain | Four Euler-family sources now invert inertial/control-frame force using desired yaw only. Zero-force and underdetermined-pitch fallback are defined and desired tilt is initialized. Physical body-force log values are preserved. This does not correct Euler singularities or QUADM PID finite-angle torque inversion. |
| YAW-08 | Medium / latent | Implemented; actual update-method regression | Four sources now construct `Eigen::Quaterniond(q0,q1,q2,q3)`. Nontrivial quaternion tests exercise actual `update()`. This was not the reported geometric MRAC cause. |
| YAW-09 | High | Implemented; target concurrency validation pending | `vehicle_state_snapshot` is published/read under one mutex. The control node consumes a single snapshot. Legacy scalar setters invalidate readiness. Concurrent publication regression passes. |
| YAW-10 | High | Implemented; PX4 takeover validation pending | `FlightActivation` uses steady mission time, continuous prearm publication, health/readiness checks and no late restart. Faults stop actuator and heartbeat publication; normal completion retains disarm retries. Confirm actual PX4 mode/arm acceptance and offboard-loss response. |
| YAW-11 | High / validation | **Open deployment gate** | Full ROS build, target timing/logging, stream replay and normal-path SIL/HIL/flight remain untested. Direct geometric initialization now rejects unset/inconsistent inertia declarations. A passed offline check does not certify flight readiness, especially given the failed torque-clipping stress case. Global QUADM/NMPC lockstep selection is unchanged. |
| YAW-12 | Medium / mission contract | Explicit contract implemented; mission migration pending | Startup-heading paths rotate with launch heading; world mode retains incoming horizontal axes. `trajectory_frame` currently accepts only `control`. No implicit absolute waypoint or external world-vector conversion is provided. |
| YAW-13 | High / frame consistency | Implemented; geometric gradient identity and joint direct-MRAC derivation established | All five geometric MRAC implementations use (G Q - Q^T G)^vee. Finite-difference potential checks, full-SPD-J matching, Lyapunov tests and actual-controller regressions pass. New-mode proof is conditional on represented uncertainty, admissible gains, exact derivatives and unsaturated continuous torque. Deployment remains under YAW-11. |
| YAW-14 | High / related controller | Open | QUADM BACKSTEPPING_GEOMETRIC still needs a dedicated derivation of its virtual-control derivative, feedforward and adaptive matching. Its shared e-modification leakage sign is corrected in this revision; that does not close the separate feedforward defect. |

## Current revision and closure boundaries

| Item | Completed | Still required |
|---|---|---|
| Diagonal reference | Three positive rates and correctly ordered Kx0=-D J0; same direct adaptive laws | Actuator-feasible per-platform tuning |
| Uncertainty declaration | Entrywise percent plus symmetric absolute tolerance matrix; nominal zeros explicitly handled | Set justified values for actual vehicle, payload, center of mass and axes |
| Consistency gate | Same production check in standalone preflight and initialization; null/invalid declarations fail | Repeat after any configuration or compiled nominal-inertia change |
| Uniform proof condition | Conservative positive lower bounds on J and sym(JD) for the declared set | Establish empirical validity of that set; reject does not prove actual instability |
| Gain admissibility | Conservative inertia-induced Kx/Kr/Theta bounds checked against inner radii | Bound additional matched coefficients within remaining Theta budget |
| Saturation | Stress test retained and reported without changing its acceptance criteria | **Failed QUADM torque-box tracking is an open deployment blocker** |
| Direct adaptation | Independent Kx/Kr/Theta gains; no maintained or reconstructed inertia estimate | No physical-parameter convergence claim |
| YAW-06 | Exact half-turn limitation retained and tested | Separate large-error strategy remains open |
| Integration | Actual controller source tests and explicit temporary test bounds | Full target builds, normal-path SIL/HIL and flight validation |

See `Diagonal_Reference_Preflight.md` for the parameter contract and commands,
`Direct_MRAC_Design.md` for the updated joint proof, and
`Validation_Diagonal_MRAC.md` for exact evidence and the failed stress scenario.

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
- [x] **YAW-05c direct MRAC implementation:** replace the physical-inertia
  experiment with independent Kx, Kr and Theta controller-gain adaptation in
  all five geometric controllers. Derive full-SPD-J matching, protect attitude
  feedback, use an attitude-aware diagonal reference and compatible gain projection.
  See `Direct-Geometric-MRAC.md` for the joint proof and its conditions. All five
  delivered geometric gain files select the direct mode; global build selection
  is unchanged. This is a source correction, not a flight-validation closure.
- [x] **YAW-05c diagonal reference / offline consistency:** support three positive
  reference rates, correct Kx0=-D J0, and check the declared entrywise inertia
  envelope, uniform SPD/damping margins and inertia-induced projection bounds.
  The percentage remains unset in flight files; preflight and initialization
  reject unset/inconsistent values. Tests use separate temporary declarations.
- [ ] **YAW-05c before flight:** set a justified entrywise percentage and absolute
  tolerances for the actual configuration; run `check_direct_mrac_preflight.py`.
  Verify additional matched-moment bounds against the remaining Theta budget.
- [ ] **YAW-05c saturation regression:** QUADM D=diag(35,30,5.5) loses tracking in
  the +/-0.08 N m torque-box stress test (about 139 degrees error after 30 s).
  Tune feasible commands/gains and address saturation before target flight.
  An inertia/reference certificate does not close this item.
- [ ] **YAW-05c robustness and target validation:** justify the ideal controller-
  gain envelope, tune gains and assess aerodynamic/filter residuals, sampling,
  applied torque and saturation. Complete the outer-loop coupling analysis and
  normal-path SIL/HIL. Seed gains and rotational-only simulations do not establish
  readiness for flight. No online inertia estimation is planned.
- [x] **YAW-05d remaining e-modification source correction:** migrate all 37
  remaining old-helper callers and fix 13 anti-leakage sites while preserving
  original gradient directions. Nonzero-state regressions cover geometric
  outer loops and the two-layer negative-regressor Kg case.
- [ ] **YAW-05d broader validation:** finish matching/robustness audits and
  production builds for other affected controller families, particularly
  BACKSTEPPING_GEOMETRIC and NMPC_HYBRID. A shared sign correction is not a proof
  of every caller's full adaptive controller.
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
