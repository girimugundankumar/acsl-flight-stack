# Updated flight-stack yaw audit — Direct MRAC revision

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
Prepared: December 8, 2026 (America/New_York). No GitHub push or flight deployment.

This revision replaces the physical-inertia experiment with direct adaptation
of independent controller gains. It retains the preceding common-frame,
initialization, feedforward, quaternion and body-gradient corrections.
“Implemented” denotes source correction and the stated standalone checks, not
production-build or flight validation. This focused YAW inventory does not claim
to reconcile the entire separate Batch 7 documentation audit.

| ID | Priority | Updated status | Evidence / remaining action |
|---|---|---|---|
| YAW-01 | Critical | Implemented; target validation pending | `include/read_pix/control_frame.hpp` now left-multiplies the measured body-to-world quaternion by the frozen world-to-control yaw quaternion. Heading/tilt sweeps and randomized invariants pass. |
| YAW-02 | Critical | Implemented; mission frame confirmation pending | The same Q transforms p−p0 and world velocity; BODY_FRD velocity is converted first. Body rates remain physical. `OdometryInitialization.control_frame` selects a documented common frame; trajectories are explicitly in control coordinates. Existing mission coordinates must be checked. |
| YAW-03 | High | Implemented; target validation pending | All Euler components derive from the corrected quaternion. Measured velocities and body rates are retained during acquisition; readiness is separate from numeric state. |
| YAW-04 | High | Shared acquisition/activation implemented; controller-specific initialization remains open | Stable prearm capture, freshness/reset checks and one-shot activation retained. New direct reference starts at measured body rate; independent gain offsets start at zero. Desired-command filters, outer-loop states, reactivation and legacy initialization still need review. |
| YAW-05 | High | Direct geometric MRAC implemented and conditionally justified; target validation open | All five geometric implementations now provide independent Kx/Kr/Theta direct adaptation, complete quadratic gyro features, protected attitude torque, attitude-aware reference and compatible scalar-gamma projection. New gain files select direct_mrac_v1. The physical-inertia experiment is removed. All remaining old-helper callers are migrated, correcting 13 additional leakage signs. Legacy matching defects persist if explicitly selected; filtering, residuals, saturation, outer-loop coupling and target validation remain open. |
| YAW-06 | Open design task | Explicitly added to the active to-do list | The current smooth law retains principal-axis half-turn equilibria. Define the required recovery envelope, select/justify a large-error strategy and validate switching/reference/adaptive behavior. Static regressions document the limitation; they do not close this task. Prioritize it after the YAW-13/MRAC foundation work. |
| YAW-07 | High | Force-to-attitude defect corrected; downstream Euler limits remain | Four Euler-family sources now invert inertial/control-frame force using desired yaw only. Zero-force and underdetermined-pitch fallback are defined and desired tilt is initialized. Physical body-force log values are preserved. This does not correct Euler singularities or QUADM PID finite-angle torque inversion. |
| YAW-08 | Medium / latent | Implemented; actual update-method regression | Four sources now construct `Eigen::Quaterniond(q0,q1,q2,q3)`. Nontrivial quaternion tests exercise actual `update()`. This was not the reported geometric MRAC cause. |
| YAW-09 | High | Implemented; target concurrency validation pending | `vehicle_state_snapshot` is published/read under one mutex. The control node consumes a single snapshot. Legacy scalar setters invalidate readiness. Concurrent publication regression passes. |
| YAW-10 | High | Implemented; PX4 takeover validation pending | `FlightActivation` uses steady mission time, continuous prearm publication, health/readiness checks and no late restart. Faults stop actuator and heartbeat publication; normal completion retains disarm retries. Confirm actual PX4 mode/arm acceptance and offboard-loss response. |
| YAW-11 | High / validation | **Open deployment gate** | Full ROS build, actual controller/platform binaries, deployed stream replay and normal-path SIL/HIL/flight remain untested. Existing lockstep selection bypasses the corrected path. |
| YAW-12 | Medium / mission contract | Explicit contract implemented; mission migration pending | Startup-heading paths rotate with launch heading; world mode retains incoming horizontal axes. `trajectory_frame` currently accepts only `control`. No implicit absolute waypoint or external world-vector conversion is provided. |
| YAW-13 | High / frame consistency | Implemented; geometric gradient identity and joint direct-MRAC derivation established | All five geometric MRAC implementations use (G Q - Q^T G)^vee. Finite-difference potential checks, full-SPD-J matching, Lyapunov tests and actual-controller regressions pass. New-mode proof is conditional on represented uncertainty, admissible gains, exact derivatives and unsaturated continuous torque. Deployment remains under YAW-11. |
| YAW-14 | High / related controller | Open | QUADM BACKSTEPPING_GEOMETRIC still needs a dedicated derivation of its virtual-control derivative, feedforward and adaptive matching. Its shared e-modification leakage sign is corrected in this revision; that does not close the separate feedforward defect. |

## Current closure boundaries

| Item | New direct_mrac_v1 implementation | Remaining work |
|---|---|---|
| Direct adaptation | Independent Kx, Kr and Theta controller gains; no maintained or reconstructed inertia estimate | No parameter-convergence or physical-identification claim |
| Attitude objective | Protected attitude torque plus attitude-aware reference; scalar Ar = -a I | Exact 180-degree equilibria remain under YAW-06 |
| Matching | Full constant SPD inertia and constant-coefficient represented matched moments | Bound unrepresented aerodynamics, derivative error and actuator residuals |
| Projection | Scalar-gamma Frobenius gain-offset projection with the proof's metric | Justify ideal-gain admissibility for each vehicle and uncertainty envelope |
| Stability | Joint continuous rotational Lyapunov inequality and conditional sublevel convergence | Robust sampled/saturated and coupled full-aircraft analysis |
| Integration | Independent 51-state RK4, measured-rate reference start; old rotational slots frozen | Target timing, filter starts, outer states and reactivation |
| Coverage | QUADM standard/2L/NA_EBCI, QRBP and X8 geometric implementations | Other MRAC families retain their own architectures and need separate matching audits |
| Selection | All five geometric gain files select direct mode; global QUADM/NMPC lockstep selection unchanged | No automatic hardware rollout; seed gains need tuning |
| Logging | All 48 direct gains plus five mode/projection flags; physical-estimate fields removed | Production logger build and actual log decoding |
| Shared e-modification | All 37 remaining old-helper callers migrated; 13 anti-leakage sites corrected | Full builds/proofs for affected BACKSTEPPING_GEOMETRIC and NMPC_HYBRID remain open |
| Legacy mode | Retained only as explicit/backward-compatible alternative | Earlier Section 6 structural defects are not fixed by selecting legacy |

See `Direct_MRAC_Design.md` for equations and assumptions, and
`Validation_Direct_MRAC.md` for measured results and test limitations. The first
hardware-oriented step is a normal-path production build and constrained SIL/HIL
with the new gains tuned to feasible applied torque. The highest observed
unconstrained requested torque in the rotational scenarios is approximately
0.934 N m; these experiments are not actuator-feasibility certification.

YAW-06 remains on the active list as a separate large-error design task. The
current revision neither introduces hybrid switching nor promises recovery from
all initial attitudes. The manuscript has not been changed.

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
  feedback, use an attitude-aware scalar reference and compatible gain projection.
  See `Direct-Geometric-MRAC.md` for the joint proof and its conditions. All five
  delivered geometric gain files select the direct mode; global build selection
  is unchanged. This is a source correction, not a flight-validation closure.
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
