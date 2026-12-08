# Flight-stack control correction to-do

Scope: `andrealaffly/ACSL-flightstack-winged`, local cumulative corrections from
base `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. No GitHub pushes are authorized.
Code correction, mathematical justification, and target validation are tracked
separately. A passed unit test is not a completed flight-validation task.

## Current work and priority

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
