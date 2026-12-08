# Rotational MRAC: Section 6 reconciliation

Scope: `andrealaffly/ACSL-flightstack-winged`, local changes on base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`, following the YAW-13 package.
Reference: the supplied `QRBP_Paper_JFI_Format.tex`, Section 6, particularly
`section_desired_orientation` and `section_inner_loop`, and the theorem
`theorem_classical_MRAC_projection` invoked from Section 3. The manuscript is
reference material and has not been edited. Equation labels below identify the
source independently of LaTeX numbering.

Status update (December 8, 2026): this report records the earlier Section 6
diagnosis and **legacy-mode** issues. The replacement direct-gain design and
its distinct proof are documented in `Direct-Geometric-MRAC.md`. All five
delivered geometric gain files now select `direct_mrac_v1`; the global build
selection is unchanged. Their entrywise uncertainty percentages are now unset
until preflight configuration, and the direct helper supports diagonal reference
damping with offline consistency checks. See `Diagonal-Reference-Preflight.md`.
The physical-inertia experiment has been removed.
The remaining 37 old-helper callers have also been migrated with 13 additional
leakage-sign corrections. References below to unchanged callers and the old
construction describe the historical Section 6 revision, not the latest code.

## Result and implemented correction

The paper identifies the intended MRAC construction. It does not resolve the
gap between rate tracking and attitude stabilization in the current inner loop.
This revision fixes a separate, definite e-modification sign defect in all five
geometric rotational implementations: QUADM MRAC_GEOMETRIC, its 2L and NA_EBCI
variants, QRBP MRAC_GEOMETRIC, and X8 MRAC_GEOMETRIC.

Let `q=e^T P B`, gate `d` be the dead-zone multiplier, and Gamma be positive
definite. For an additive control term `+K^T phi`, the update before projection is

\[
\dot{\hat K}=d\Gamma[-\phi q-\sigma\|q\|\hat K].
\]

For the subtractive term `-Theta^T Phi`, it is

\[
\dot{\hat\Theta}=d\Gamma_\Theta[\Phi q-\sigma_\Theta\|q\|\hat\Theta].
\]

The old helper encoded the gradient sign in Gamma, which also flipped the
leakage sign. Consequently the Theta update had **positive leakage**. At zero
regressor and nonzero q, it increased parameter magnitude. The new
`signed_adaptive_update.hpp` separates the control-term sign from Gamma and
always damps the estimate. It returns an evaluated, owning matrix. The owning
return is an API guarantee, not a claim that the old expression caused a
demonstrated flight-time lifetime failure.

The three rotational updates now use this API. Gains, projection, dead-zone
thresholds, reference dynamics, actuator allocation, and other controllers'
adaptive laws retain their existing definitions. In particular, this revision
does not fix the remaining positive-Gamma calls to the old helper in outer
loops and other controller families; these are explicitly queued below.

For the isolated leakage term, with `W=0.5 tr(K^T Gamma^{-1} K)`,
`Wdot=-d sigma ||q|| ||K||_F^2 <= 0`. This is dissipation of the **estimate**,
not a claim of nonpositive derivative for the estimation error about an unknown
nonzero ideal parameter. Leakage normally introduces a residual in that latter
analysis. The gate still freezes both terms when `||e|| <= delta e0`, ramps
linearly up to `e0`, and equals one above `e0`. It does not freeze throughout
the whole ball of radius `e0`.

## Paper-to-code reconciliation

| Item | Supplied Section 6 | Current code / conclusion |
|---|---|---|
| Angular velocity coordinates | Desired rate transported into the current body frame | Consistent with the earlier correction; distinguish vector acceleration from component derivative. |
| Desired acceleration | Defines `alpha_d = dot(omega_d^J) + omega cross omega_d^J` | This is a transported physical acceleration. The rate-reference equation `eqn_omega_cmd` uses the ordinary component derivative `dot(omega_d^J)`. Substituting alpha_d directly there is inconsistent. The earlier patch supplies the ordinary derivative. |
| Baseline acceleration | `eqn_rotational_baseline_control` contains `-Ibar dot(omega_ref)` | Nominal cancellation for `e=omega-omega_ref` needs the positive sign. The earlier patch remains justified; copying the manuscript sign back would reintroduce the defect. |
| Attitude vector | `eqn_rotation_error_in_R` is `sum a_i e_i cross Q e_i` | This is the desired-frame gradient. Body-coordinate torque needs `Q^T` transport; YAW-13 supplies it. For a pure axis-i rotation the local gain involves the other two weights, not just a_i. |
| Reference model | `x_ref=omega_ref`; command has desired rate, its derivative and reference-rate integral error | No attitude-error feedback appears in this model. The cited rate-tracking theorem does not establish attitude convergence. |
| Baseline augmentation | Declares the ideal coefficient on `u_BL` to be the identity | Current adaptive torque subtracts the estimated baseline block. Exact ideal cancellation removes the entire baseline, including attitude feedback. |
| Parameter admissibility | The invoked Section 3 theorem requires the ideal gain to belong to the projection set | The code's outer Frobenius radius for Theta is 0.25 in all five gain files; the identity baseline block alone has norm sqrt(3). |
| Inertia regressor | Four terms, including `omega_z^2-omega_x^2`, for the stated xz-coupled inertia | The five implementations retain only three cross products for gyro terms. This cannot represent the full non-diagonal-inertia gyro moment. QRBP also uses a wing-only aerodynamic regressor rather than all six manuscript terms. |
| Input effectiveness | Section 3 requires positive **diagonal** Lambda; Section 6 moves off-diagonal coupling into xi | Physical body-coordinate input map is the full inverse inertia. SPD alone does not satisfy the diagonal assumption. B=I is not by itself a defect; the decomposition and the bounded residual must be justified. |
| Robustification | Section 6 invokes projection-based MRAC | Code adds dead-zone and e-modification; NA_EBCI adds another torque. The cited theorem is not automatically a proof for these additions. |

## Why rate matching does not retain the attitude controller

Partition the estimated uncertainty matrix by its baseline-torque rows, Theta_b,
and its remaining rows, Theta_h. The implemented torque is

\[
\tau=(I-\hat\Theta_b^{T})\tau_{BL}
       +\hat K_x^{T}\omega+\hat K_r^{T}r-\hat\Theta_h^{T}h.
\]

Consider a fixed desired attitude, zero measured and reference rates, zero
reference integral, zero desired-rate derivative and zero aerodynamic moment.
Then `e=0`, `r=0`, `h=0`, but at a general attitude error

\[
\tau_{BL}=-\bar J K_p g_B\ne0.
\]

The rate-only reference remains at zero. Requiring exact matching for all nearby
attitude errors therefore requires `Theta_b^T=I`: Kp and Jbar are nonsingular,
and g_B ranges over a neighborhood of zero. This is also the explicit baseline
coefficient in the manuscript's augmented regressor. At that ideal block the
restoring torque vanishes for **every** stationary attitude, including small
nonzero errors, rather than only the special half-turn equilibria of YAW-06.

The tests inject this block solely as an algebraic counterexample. It is outside
the configured set and is not claimed to be a reachable adaptive state. The
actual nominal state with zero estimates retains restoring torque and hence
initially leaves zero rate error in order to correct attitude. That is the
conflict between the two objectives in the present construction.

For diagonal actual inertia and exactly represented gyro/aero terms, classical
matching gives `Kx*^T=J A_ref`, `Kr*^T=J`, and `Theta_b*^T=I`. This illustration
must not be extended to the full non-diagonal inertia using only the three
existing gyro regressors. Increasing projection radii alone is not a remedy.

## Corrected nominal energy versus the implemented adaptive signal

Use `Q=Rd^T R`, `G=diag(a_i)`, `U=tr[G(I-Q)]`,
`g_B=(GQ-Q^T G)^vee`, `v=R^T Rd Omega_d`,
`e=omega-omega_ref`, and `z=omega_ref-v`. Then

\[
\dot U=g_B^T(e+z).
\]

For exact nominal inertia/aerodynamics and the corrected baseline,

\[
\dot e=-K_p g_B-K_d e+J^{-1}\tau_{ad}.
\]

For the supplied symmetric diagonal Kp and Kd, the candidate
`V=U+0.5 e^T Kp^{-1} e` satisfies

\[
\dot V=-e^T K_p^{-1}K_d e+g_B^T z
        +e^T K_p^{-1}J^{-1}\tau_{ad}.
\]

The implemented adaptive signal is `e^T P`, with P obtained from the rate-only
model `A_ref=-Kp_omega_ref`. It cannot simply be asserted to cancel the last
term of this candidate. Conversely, the usual rate-only MRAC Lyapunov function
assumes matching that absorbs the baseline. These are different analyses.
This is a gap in the claimed justification, not a proof that no alternative
Lyapunov function could work. Reference lag, derivative-estimation error,
saturation and the coupled outer loop require additional terms/assumptions.

## Projection: bounded estimates do not establish the required inequality

The current operator stacks every matrix entry into a single vector and uses
the Euclidean Frobenius ball. With `h=(||X||_F^2-x_max)/epsilon` and outward
update Y, it subtracts the radial component scaled by h. At the outer boundary
it removes outward radial motion in continuous time. This alone does not prove
the weighted parameter inequality used in the MRAC argument, nor invariance
under finite RK4 steps.

For positive diagonal Lambda, the parameter Lyapunov term in the classical
matching calculation is `tr(tildeX^T Gamma^{-1} tildeX Lambda)`. Even with Gamma=I,
the existing whole-matrix projection need not satisfy

\[
\operatorname{tr}[(X-X^*)^T(\operatorname{Proj}(X,Y)-Y)\Lambda]\le0.
\]

An executable counterexample uses
`X=diag(0.1,1.1,0)`, `X*=diag(0.9,0,0)`, `Y=X`,
`Lambda=diag(100,0.01,1)`, `x_max=1`, `epsilon=1`.
The ideal lies strictly in the inner ball and X lies in the transition shell.
The expression equals **+1.757338**, violating the required sign. These are
diagnostic values, not the aircraft's configured Lambda. General nonscalar
Gamma introduces another metric issue. Consequently a Gamma-only change to
the whole-matrix radial correction is insufficient.

A justified option for diagonal Lambda is **columnwise, Gamma-aware** convex
projection. For column j with normal n_j, subtract
`h_j Gamma n_j (n_j^T Y_j)/(n_j^T Gamma n_j)` when outward. The j-th Lyapunov
correction is then a nonpositive quantity multiplied by positive lambda_j,
provided the ideal column lies in its specified inner set. Adopting this
requires column bounds that contain the intended ideal and deliberate torque
limits; it changes the feasible set. It has not been silently substituted in
this patch. A full, unknown, nondiagonal Lambda needs a different justification.

## Remaining model and robustification obligations

- For `omega=(p,0,0)` and off-diagonal J, `omega cross J omega` generally
  contains terms proportional to p^2, whereas the three cross-product
  regressors all vanish. Nominal gyro cancellation still works with the
  corrected baseline and exact J; this observation concerns representation of
  general inertia uncertainty and ideal matching after baseline cancellation.
- The manuscript's off-diagonal input residual contains the applied torque.
  A usable bound must include this dependency, aerodynamic cross-coupling and
  the claimed rate/flight envelope. Assuming bounded xi is not a derivation of
  that bound. Actuator clipping can bound the physical torque while introducing
  a separate commanded-versus-applied input error.
- In NA_EBCI, with B=I and q_column=P e, its negative q_column direction has
  `e^T P J^{-1} tau_ebci <= 0` for SPD J and positive configured coefficient.
  Missing explicit J multiplication is therefore not by itself a sign defect.
  Its bound, gate and compatibility with a full attitude proof remain open.
- Other uses of `AdaptiveLawDeadZoneEMod` with a positive Gamma and subtractive
  parameter control retain the anti-leakage issue. Migrate them using each
  controller's actual control sign and add nonzero-state regressions. Do not
  reverse Gamma globally: that would also reverse the required gradient.

## Recommended next implementation

Retain the Section 6 architecture only after giving its reference model an
attitude objective. A useful starting point, before integral/filter terms, is

\[
\dot\omega_{ref}=-K(\omega_{ref}-v)+\dot v-c g_B,
\qquad K=K^T>0,\quad c>0.
\]

Here r contains the attitude correction. Under **ideal exact rate matching**
(`e=0`), `z=omega_ref-v` obeys `dot z=-Kz-c g_B` and
`W=cU+0.5||z||^2` satisfies `dot W=-z^T K z`. Thus ideal cancellation of the
baseline no longer discards the attitude objective. When `e!=0`, the extra
term is `c g_B^T e`, which must be handled jointly with the adaptive error
dynamics; this short identity is not a complete adaptive proof. The existing
reference integral, derivative filters and actuator constraints also require
analysis. Smooth-law half-turn equilibria still remain (YAW-06).

Alternatively, adopt a composite geometric error and inertia-parameterized
adaptive torque with a corresponding new proof. That is a larger redesign.
The recommended order is to resolve the attitude-aware reference and matching
model, then choose admissible parameter sets and weighted column projection,
then implement and validate the full adaptive loop. In parallel, the remaining
anti-leakage callers can be corrected as an isolated coding batch. Neither
arbitrary projection enlargement nor disabling adaptation closes these issues.

No manuscript revision, gain retuning, new controller selection, GitHub push,
flight certification or full adaptive stability claim is part of this batch.
