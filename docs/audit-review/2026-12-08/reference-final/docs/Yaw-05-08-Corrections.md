# YAW-05–08: rotational feedforward and desired-attitude corrections

This revision builds on the common control-frame patch for commit
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. It changes five geometric MRAC
implementations and four Euler-controller implementations. No gains or build
selections are changed. No hybrid attitude controller is introduced.

## Coverage

| Platform | Controllers | Corrections |
|---|---|---|
| QUADM | MRAC_GEOMETRIC, MRAC_GEOMETRIC_2L, MRAC_GEOMETRIC_NA_EBCI | YAW-05; YAW-06 documented/tested |
| QRBP | MRAC_GEOMETRIC | YAW-05; YAW-06 documented/tested; aerodynamic moment subtraction retained |
| X8 | MRAC_GEOMETRIC | YAW-05; YAW-06 documented/tested |
| QUADM | PID | YAW-07 and YAW-08 |
| QRBP | PID_OMEGA, MRAC_OMEGA, MRAC_OBSERVER | YAW-07 and YAW-08 |

The implementations share `attitude_commands.hpp`. The geometric controllers'
adaptive laws, gains, projection, error definitions and allocation are retained.
The updated baseline is also passed to the existing augmented adaptive regressor.

## YAW-05: torque balance and derivative convention

Use the physical body-frame rigid-body equation

$$
J\dot\omega+\omega\times(J\omega)=\tau+\tau_{\rm aero}.
$$

The implementation defines $e_\omega=\omega-\omega_{\rm ref}$ and computes
$\dot\omega_{\rm ref}$ from its reference-model differential equation. Therefore
the nominal baseline is now

$$
\tau_{\rm base}=\omega\times(J\omega)
+J\left[\dot\omega_{\rm ref}-K_p\Xi_e-K_d e_\omega\right]
-\widehat\tau_{\rm aero}.
$$

For the nominal inertia, exact aerodynamic cancellation, no additional adaptive
or EBCI input, and no saturation, substitution gives exactly

$$
\dot e_\omega=-K_p\Xi_e-K_d e_\omega.
$$

This fixes the extra multiplication of the gyroscopic torque by inertia, the
negative acceleration sign, and the use of a desired acceleration in place of
the derivative of the actual rate reference. In particular, at zero rates and
zero feedback errors, a positive desired/reference yaw acceleration produces a
positive yaw torque. With an arbitrary nonzero reference-model lag, the
cancellation still uses its actual computed derivative.

The desired angular velocity is constructed as

$$
v=\omega_d=R^{\rm T}R_d\Omega_d.
$$

Its ordinary body-component derivative is

$$
\dot v=-\omega\times v+R^{\rm T}R_d\dot\Omega_d.
$$

The existing differentiator filters **v itself**, not $\Omega_d$. Its output
already estimates $\dot v$. The previous addition of $\omega\times v$ converted
that estimate into a different quantity, although the reference model then used
it as a component derivative. The correction sets `alpha_d` to the filter output
without that addition. The member and logged column retain their names for
compatibility; their documented meaning is now filtered $\mathrm d\omega_d/
\mathrm dt$ in current body coordinates.

Writing $z=\omega_{\rm ref}-v$ and $\dot\eta=z$, the existing component reference
model, with $A_{\rm ref}=-K_{p,\rm ref}$ and $B_{\rm ref}=I$, becomes

$$
\dot\omega_{\rm ref}=-K_{p,\rm ref}z-K_{i,\rm ref}\eta+\widehat{\dot v},
\qquad
\dot z=-K_{p,\rm ref}z-K_{i,\rm ref}\eta+
\left(\widehat{\dot v}-\dot v\right).
$$

Thus there is no artificial transport forcing when the derivative estimate is
exact. The filter still has finite bandwidth; this is not an exact-differentiation
claim.

These are algebraic consistency results for the nominal baseline and reference
model. They are not a new stability proof for the entire adaptive implementation.
Its Lyapunov/matching assumptions, weighted attitude error, differentiators,
and parameter-projection limits still require theorem-level and closed-loop
validation under the agreed unsaturated-actuation assumption. Users manage
saturation avoidance. Keeping the regressor dimensions and gain values does
not establish that earlier tuning or a proof automatically carries over.

## YAW-06: large-attitude-error limitation — open follow-on task

The initial YAW-05–08 revision documented and tested the existing smooth law
without a hybrid redesign. YAW-06 is now explicitly queued as an open design task
in [Control correction to-do](Control-Correction-TODO.md). The subsequent
[YAW-13 body-gradient correction](Yaw-13-Body-Gradient.md) fixes its frame
convention while retaining the principal-axis half-turn equilibria. For the code's diagonal attitude weights
$G=\operatorname{diag}(a_1,a_2,a_3)$, a pure yaw error satisfies

$$
\Xi_{e,z}=(a_1+a_2)\sin(\Delta\psi).
$$

This is nonlinear feedback, not a small-angle approximation. Its magnitude
increases up to 90 degrees and then decreases toward zero at 180 degrees.
At exact principal-axis half turns the attitude restoring term vanishes. When
rates, reference acceleration and other torque terms are also zero, that is an
undesired nominal equilibrium. At nonzero rates the damping term can still act.

Tests evaluate the actual controller error/torque at 0, 5, 90, 170, 179, 180,
181, 190, 270, 355 and 360 degrees, and all three principal-axis half turns.
They verify the limitation rather than declaring it removed. Static checks of
this curve do not establish closed-loop recovery at 179 degrees under motor
limits, sensor delay or adaptation.

For commanded large yaw changes, use feasible smooth rate/acceleration
references and test both directions across the wrap boundary. This patch does
not add a reference governor or certify a particular angular envelope. An
initial absolute heading of 180 degrees is a separate matter: the corrected
startup-heading frame can make its initial *relative* yaw error zero.

A smooth attitude controller on SO(3) cannot be assumed globally asymptotically
stabilizing. A quaternion representation alone does not remove the topological
obstruction. A hybrid design would require its own switching logic, analysis,
noise handling and adaptive integration.

## YAW-07: invert force using desired yaw

The Euler-family controllers previously used $R^{\rm T}\mu$ from the measured
full attitude to construct absolute desired roll and pitch. A vehicle already
correctly pitched 20 degrees could therefore be commanded toward zero pitch.

For the FRD thrust convention,

$$
\mu=-T R_z(\psi_d)R_y(\theta_d)R_x(\phi_d)e_3.
$$

Let $h=R_z(-\psi_d)\mu/T$ for $T=\|\mu\|>0$. On the chosen roll branch,

$$
\phi_d=\operatorname{atan2}\!\left(h_y,\sqrt{h_x^2+h_z^2}\right),
\qquad
\theta_d=\operatorname{atan2}(-h_x,-h_z).
$$

Only the requested yaw appears in this inversion. The implementation uses a
stable norm and `hypot`, avoiding the roundoff-sensitive square root of
$1-(\mu_y/T)^2$. `mu_tran_J` remains the measured-body force for existing logs;
it is not redefined as a yaw-frame quantity.

At thrust at or below $10^{-9}$ N, the direction is treated as undefined and the
previous desired tilt is retained. At pure lateral force, pitch is undetermined
and the previous pitch is retained. Desired tilt is initialized explicitly to
zero so the first-call fallback is defined. These branches prevent division by
zero; they do not guarantee physical flight feasibility. In particular, minimum
motor thrust may prevent realizing a zero requested force.

Finite force and yaw inputs are required. This patch does not add a complete
nonfinite-controller-output watchdog. Euler kinematic singularities and the
QUADM PID's incomplete finite-angle torque inversion remain separate issues;
correct force reconstruction is not a claim of globally valid Euler control.

## YAW-08: quaternion components

All four affected Euler-family `update()` methods now construct
`Eigen::Quaterniond(q0, q1, q2, q3)`, preserving the scalar-first input order.
This replaces assignment of q1 to z followed by overwriting z with q3. Actual
controller update-method tests verify a nontrivial quaternion, not just identity.
Normalization/validity in the normal-flight path remains the responsibility of
the common state-ingestion layer; the constructor does not silently change a
caller's input.

## Tests and boundaries

Run the standalone mathematical tests and actual-controller tests:

```bash
python3 src/acsl_flight/test/run_yaw_controller_tests.py
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_yaw_controller_tests.py --sanitize
```

Pinned Eigen/JSON submodules and Boost headers are required. If Boost is not in
the system include path, pass `--boost-include /path/containing/boost`.
`--core-only` runs the independent helper tests. The helper test is also
registered as `attitude_command_tests` in CMake's BUILD_TESTING section.

The runner compiles the complete actual controller source and actual gains,
filter/adaptation code and polynomial trajectory implementation. It temporarily
exposes private members for tests and substitutes a no-op logging backend.
The test-only copy of global configuration selects normal-flight trajectory
mode by default; `--trajectory-mode lockstep` selects the actual lockstep
trajectory instead. Repository build selections are not edited.

The tests call actual update, desired-attitude and rotational-control methods;
they are not full mission simulations and do not integrate the complete adaptive
closed loop. They do not qualify ROS/DDS, logging, PX4, actuator hardware,
SIL/HIL or flight. Sanitizer runs with `detect_leaks=0` check address and undefined
behavior diagnostics, not leaks. See the delivered validation report for actual
run outcomes.

## Theory references and attribution

The equations above are derived for the inspected implementation. The following
primary sources provide context, not a proof of this repository's adaptive law:

- T. Lee, M. Leok and N. H. McClamroch, *Geometric Tracking Control of a Quadrotor
  UAV on SE(3)*, CDC 2010: [author-hosted paper](https://mleok.science/pdf/LeLeMc2010_quadrotor.pdf).
- C. G. Mayhew, R. G. Sanfelice and A. R. Teel, *On Quaternion-Based Attitude Control
  and the Unwinding Phenomenon*: [author-hosted preprint](https://hybrid.soe.ucsc.edu/sites/default/files/preprints/47.pdf).
