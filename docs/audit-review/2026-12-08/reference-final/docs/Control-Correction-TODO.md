# Flight-stack control correction to-do

Scope: `andrealaffly/ACSL-flightstack-winged`, local cumulative corrections from
base `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. No GitHub pushes are authorized.
Code correction, mathematical justification, and target validation are tracked
separately. A passed unit test is not a completed flight-validation task.

## Agreed scope (December 8, 2026)

Control design assumes unsaturated actuation. Vehicle sizing, trajectory selection
and saturation avoidance are the users' responsibility. No motor-thrust percentage,
actuator-limit enforcement or saturation compensation is requested. Historical
stress-test failures remain recorded as failures, but are not mandated closure
gates. Inertia uncertainty and adaptive-gain bounds are separate model assumptions.

## Current work and priority

- [x] **FS-006 — stage-dependent integration source correction:** unpack each
  supplied RK stage and recompute continuous-state derivatives in the eleven
  state-dependent callbacks. Standalone NMPC's held-error integral correctly
  has a constant RHS. Keep optimizer solves, reset events, direct-MRAC advancement
  and logging outside stages. See `Numerical-Integration.md` and the separate
  validation report for tested coverage and remaining target work.
- [x] **FS-007 — QUADM PID filter ordering:** acceleration filters now consume
  the current stage's desired-rate output. Historical QRBP PID/MRAC_PID paths
  are absent from this source base; they are not silently restored or repaired.
- [ ] **FS-006 target validation:** measure callback timing and stack use;
  complete ROS/PX4 build and normal-path SIL/HIL evidence. Numerical convergence
  tests do not establish sampled closed-loop stability or flight readiness.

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
- [ ] **YAW-05c robustness and target validation:** justify the ideal controller-
  gain envelope, tune gains and assess aerodynamic/filter residuals, sampling,
  and commanded torque under the unsaturated model. Complete the outer-loop coupling analysis and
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
- [x] **YAW-04 source correction and host tests:** define runtime storage, seed reference
  models from the latest settled measurement and command filters from their actual
  initial inputs; preserve acquisition/arming timing and evolved states. See
  [initialization design](Yaw-04-Controller-Initialization.md) and
  [traceable audit](audits/YAW-04/Issue-Register.md).
- [ ] **YAW-04 target validation:** complete production ROS/PX4 build, measure
  startup timing, and validate physical startup transients through SIL/HIL and flight.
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
   initial yaw error, or general attitude recovery under the agreed unsaturated
   actuation model. Preserve the distinction from absolute launch heading.
2. Select and justify a strategy for undesired equilibria, such as an appropriate
   hybrid attitude design. Quaternions alone do not solve the topology issue.
3. Establish switching/hysteresis, noise behavior, command continuity
   and consistency with reference/adaptive states. Provide the corresponding
   stability argument and operating assumptions before calling the design closed.
4. Test exact and near principal-axis half turns, nonprincipal combined rotations,
   both yaw directions, wrap crossings, sensor noise. Separate
   mathematical tests from actual closed-loop SIL/HIL and flight evidence.

## Why YAW-13 comes first

YAW-13 corrects a frame inconsistency for general coupled rotations. A large-error
strategy built on that inconsistent feedback would inherit the defect. YAW-06 is
therefore queued as genuine design work after establishing the rotational
foundation, rather than being dropped or treated as permanently accepted.
