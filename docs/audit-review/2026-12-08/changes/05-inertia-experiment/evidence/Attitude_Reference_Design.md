# Attitude-aware reference with physical-inertia adaptation

Repository: `andrealaffly/ACSL-flightstack-winged`. This revision follows the
Section 6 correction package on audited base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. Nothing is pushed to GitHub.

## Implementation and selection

A new, explicitly selectable **experimental** rotational design is integrated
in QUADM MRAC_GEOMETRIC, MRAC_GEOMETRIC_2L, MRAC_GEOMETRIC_NA_EBCI, QRBP
MRAC_GEOMETRIC and X8 MRAC_GEOMETRIC. It shares one implementation in
`include/utils/flightstack_helpers/attitude_reference_mrac.hpp`.

In the selected controller's gains JSON, `rotational_design` accepts:

- `legacy`: the preceding corrected rotational implementation; this remains the
  checked-in setting in all five files. Missing selectors retain this setting.
- `attitude_reference_inertia_v1`: the new design, using the explicit
  `ATTITUDE_REFERENCE_INERTIA` settings in the same file.

Selection is startup-only; hot switching between designs is not supported.
Unknown selections and invalid enabled-mode settings fail configuration.
The tests select the new mode in memory and exercise actual source methods;
no repository selection or deployed controller was changed. This is a new
adaptive parameterization, not a claim that Section 6's original Kx/Kr/Theta
architecture has acquired a proof by changing its reference command alone.

## Why the reference integrator and old adaptation are excluded

Adding attitude feedback to the old rate reference while retaining its integral
of reference-rate error permits stationary solutions with
`Ki * integral = -c * g`. Such solutions can have nonzero attitude error.
The new design has no reference integral. It also does not reuse the old
Kx/Kr/Theta estimates, baseline-cancellation regressor, or stacked-matrix
projection. Their matching and metric issues remain documented in the preceding
audit. The rotational EBCI addition is excluded from this new design, including
when its legacy enable flag is true. The NA_EBCI outer-loop behavior is retained.

## Model and definitions

Use the body-coordinate rigid-body equation

\[
J\dot\omega+\omega\times J\omega=\tau+M_a,
\qquad J=J^T>0,
\]

with constant actual J. Let `R` and `Rd` map current and desired body coordinates
to the common control frame. Define

\[
Q=R_d^T R,\quad G=\operatorname{diag}(a_1,a_2,a_3),\quad
U=\operatorname{tr}[G(I-Q)],\quad g=(GQ-Q^TG)^\vee,
\]
\[
v=R^TR_d\Omega_d,\quad z=\omega_r-v,\quad e=\omega-\omega_r.
\]

Then `dot U=g^T(e+z)`. All rate vectors in the implementation use current-body
components. The desired derivative is the **ordinary component derivative**
`dot v`, not `dot v+omega cross v`.

The new reference dynamics and torque are

\[
\dot\omega_r=\dot v-Kz-cg,
\]
\[
\tau=\hat J\dot\omega_r+\omega\times\hat J\omega-k_R g-D e-\bar M_a,
\]

where `c>0`, `k_R>0`, and K,D are positive diagonal matrices. The reference
contains the attitude objective; the additional `-k_R g` torque cancels the
attitude/rate coupling in the joint energy derivative. It must not be removed
on the assumption that the reference term makes it redundant.

## Six physical parameters and exact matching

Factor the nominal inertia as `J0=L L^T`. Use an orthonormal basis of symmetric
3-by-3 matrices: the three unit diagonal matrices followed by the xy, xz, yz
symmetric off-diagonal matrices with entries `1/sqrt(2)`. Denote them E_i and set

\[
M_i=L E_i L^T,\quad
J(\theta)=J_0+\sum_{i=1}^{6}\theta_iM_i,
\quad
Y_i=M_i\dot\omega_r+\omega\times M_i\omega.
\]

Every symmetric constant inertia has such a representation. The nominal torque
uses J0 and the adaptive torque is `Y hat(theta)`. The regressor includes square
rate terms associated with products of inertia; it is not limited to the three
cross products in the previous implementation. No inverse of the estimated
inertia is used in the command.

For exact aerodynamic cancellation, the physical error equation is

\[
J\dot e=-k_R g-D e+Y\tilde\theta,
\qquad \tilde\theta=\hat\theta-\theta^*.
\]

This replaces the old rate-only linear matching target. It does not require an
unknown diagonal input-effectiveness matrix or an identity baseline-cancellation
parameter. Full non-diagonal positive-definite actual inertia is included.
Unknown aerodynamic coefficients, time-varying inertia, rotor dynamics and
external moments are not automatically covered by this six-parameter model.

## Projection and the joint Lyapunov inequality

The configuration supplies a scalar adaptation rate `gamma>0` and radii
`0<rho_inner<rho_outer<1`. Define

\[
h(\hat\theta)=\frac{\|\hat\theta\|^2-\rho_{inner}^2}
{\rho_{outer}^2-\rho_{inner}^2}.
\]

For the proof configuration, with leakage and dead-zone disabled, the
unprojected update is `y=-gamma Y^T e`. When h>0 and `hat(theta)^T y>0`, the
operator returns `y-h hat(theta) [hat(theta)^T y]/||hat(theta)||^2`; otherwise
it returns y. If `||theta*||<=rho_inner`,

\[
\tilde\theta^T[\operatorname{Proj}(\hat\theta,y)-y]\le0.
\]

Here the adaptive state is one physical six-vector and gamma is scalar.
There is no unknown output-weighting Lambda in its parameter metric. Thus the
matrix-projection counterexample from the preceding audit does not apply to
this parameterization; it still applies to the unchanged legacy construction.

Consider

\[
V=k_R U+\frac{k_R}{2c}\|z\|^2+\frac12 e^T J e
  +\frac{1}{2\gamma}\|\tilde\theta\|^2.
\]

Combining the reference, rigid-body and adaptive equations gives

\[
\dot V\le -\frac{k_R}{c}z^TKz-e^TDe.
\]

Both g-z terms and g-e terms cancel, as does `e^T Y tilde(theta)`. This is the
joint inequality missing from a simple addition of `-c g` to the old reference.
For a **constant desired attitude**, exact aerodynamic cancellation, constant J,
continuous-time actuation without clipping, and the stated ideal-parameter
bound, LaSalle's argument applies on a compact sublevel set: the zero-dissipation
invariant set has e=z=0 and g=0. The condition

\[
V(0)<2 k_R\min\{a_1+a_2,a_1+a_3,a_2+a_3\}
\]

excludes every undesired critical attitude, so attitude and angular-rate errors
converge to zero in that sublevel. Parameter convergence to the actual inertia
is not claimed. At the implemented warm start, e(0)=0 and hat(theta)(0)=0,
a checkable sufficient certificate using only the assumed inner bound is
`k_R U(0) + k_R/(2c) ||omega(0)-v(0)||^2 + rho_inner^2/(2 gamma)`
strictly below the same critical value. This bound can be conservative; the
code does not enforce it or claim arbitrary-state recovery. The joint inequality also holds for moving references with the
exact ordinary derivative, but the autonomous LaSalle argument must not simply
be copied to a general time-varying tracking claim.

Because `||sum theta_i E_i||_2 <= ||theta||_2`, a projected estimate satisfies

\[
(1-\rho_{outer})J_0\preceq\hat J\preceq(1+\rho_{outer})J_0.
\]

The default experimental radii 0.2 and 0.3 refer to the Frobenius norm of the
**relative symmetric inertia correction** `L^{-1}(J-J0)L^{-T}`, not a torque
parameter or componentwise percentage. Actual membership in the inner set is
an operating assumption requiring identification/evidence. Positive definiteness
of an estimate does not assert all rigid-body inertia realizability constraints.

## Robustification, filtering and saturation limits

Settings permit optional leakage and a ramp dead-zone on `||e||`; defaults are
zero, which is the configuration used for the theorem and convergence tests.
With gate d and leakage sigma, the unprojected update becomes

\[
y=-\gamma d[Y^Te+\sigma\|e\|\hat\theta].
\]

The remaining parameter terms in Vdot are
`(1-d)e^T Y tilde(theta) - d sigma ||e|| tilde(theta)^T hat(theta)`.
They cannot be discarded or called nonpositive without further bounds.

Let `delta_nu` be the error in the supplied ordinary derivative and let
`delta_tau` include applied-minus-requested torque and residual aerodynamic or
external moments. Additional terms are

\[
\frac{k_R}{c}z^T\delta_\nu+e^T\delta_\tau.
\]

A robust/ultimate-bound or constrained-control result needs bounds and an
appropriate analysis of these terms. The clipping stress test illustrates the
limitation: it recovers in that one scenario, but its energy temporarily grows.
A three-axis torque box is not the aircraft's thrust-allocation feasible set.

## Integration, initialization and logging

The module warm-starts its reference at the first finite measured body rate and
starts its relative inertia estimate at zero (nominal inertia). It retains
measured rates and the geometric attitude error. It imports neither the old
reference integral nor the old adaptive estimates. This closes warm-start
consistency for these **new rotational states only**; desired-attitude/derivative
filters and outer-loop states retain their earlier initialization.

The nine new states (three reference rates and six parameters) use an independent
RK4 implementation that reevaluates their RHS at intermediate stages, holding
sampled measurements fixed and subdividing into at most 2 ms internal steps.
The accepted external step is finite and in `(0,0.1]` seconds. One new command
sample is required per advance. The old controller RHS ignores its intermediate
RK state; it is not reused for the new dynamics. Existing old rotational slots
are frozen in the new mode; the surrounding translational slots, including the
2L states after them, remain active and retain their previous integration method.

After each internal step, radial projection onto the outer parameter ball
prevents finite-step parameter escape. For scalar gamma and an ideal inside the
ball, that projection cannot increase the parameter-error energy. This discrete
fact is not a proof of sampled-data stability for the whole aircraft. The new
module's state is independent of legacy RK unpacking; two actual update/run
cycles verify it is preserved and advanced once.

The existing omega-reference, error and torque log fields are populated from the
new design. Nine fields are added to each affected logger: mode active, six
relative inertia parameters at command time, continuous projection active, and
discrete projection active for the completed integration step. Old Kx/Kr/Theta
log fields are inactive in this mode. The command-rate field represents the
algebraic input `dot(omega_r)+Kp_omega_ref*omega_r` for logging compatibility;
it is not used by the new adaptive law.

## Configuration seeds and validation boundary

The supplied settings are **untuned experimental seeds**. K uses the existing
reference damping diagonal, D uses the product of nominal inertia diagonal and
old derivative-gain diagonal, c uses the minimum old proportional gain, and k_R
uses the minimum nominal diagonal stiffness. These do not preserve all previous
axis gains. The QRBP seed uses the no-ZED nominal diagonal; enabling different
hardware requires retuning/review. No parameter membership or actuator-feasibility
claim follows from these seed choices.

The actual controllers retain their desired-frame construction, derivative
filters, outer loops, mixer and thrust clipping. The new proof is a rotational
subsystem result; it does not certify those components or the coupled aircraft.
The legacy outer-loop anti-leakage callers are not corrected by selecting this
new rotational mode. Full ROS/PX4 builds, logger runtime validation, estimator
replay, failure/takeover behavior, normal-path SIL/HIL and flight remain pending.
Invalid enabled-mode inputs or steps throw rather than producing an unchecked
command; integration with the deployed failure response still requires target
validation. The checked-in legacy selection avoids an implicit flight rollout.

YAW-06 remains open: this is a smooth attitude design with principal-axis
half-turn equilibria. No hybrid switching or global recovery guarantee has been
introduced. See the validation report for the exact-half-turn regression.
