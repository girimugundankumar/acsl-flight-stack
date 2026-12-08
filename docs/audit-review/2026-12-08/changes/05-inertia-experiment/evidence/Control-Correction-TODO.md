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
