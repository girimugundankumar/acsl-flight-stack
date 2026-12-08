# Direct geometric MRAC: implementation and justification

Repository: `andrealaffly/ACSL-flightstack-winged`. Local revision, December 8,
2026. Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.
No GitHub push or flight deployment has been performed.

## What is adapted

`direct_mrac_v1` adapts three independent controller-gain matrices:
Kx (3 by 3), Kr (3 by 3), and Theta (10 by 3). It does not estimate,
reconstruct, invert, or impose physical constraints on an online inertia matrix.
The matrices can become nonsymmetric, and updates do not preserve `Kx = -D Kr`.
Ideal matching gains depend on unknown plant constants in the analysis, as in
direct MRAC; they are not calculated online.

Constant nominal inertia J0 is used during configuration for nominal controller
gains and offline uncertainty checks.
The adaptive states are independent deviations from those gains. Tracking does
not imply parameter convergence or physical identification. Tests explicitly
verify independent gain evolution. The earlier physical-inertia experiment has
been removed and is superseded by this design.

This is a coupled geometric direct-MRAC design with an attitude-aware reference.
It changes the audited Section 6 construction; the original autonomous linear
rate-error theorem does not apply unchanged. The supplied manuscript is unedited.

## Coordinates, plant and reference model

Let R and Rd map current and desired body coordinates into the common control
frame, and let omega be measured physical body angular velocity. Define

$$
Q=R_d^{\rm T}R,\qquad G=\operatorname{diag}(a_1,a_2,a_3)>0,
\qquad U(Q)=\operatorname{tr}[G(I-Q)],
\qquad g=(GQ-Q^{\rm T}G)^\vee.
$$

Here g is in current body coordinates. For `v = R^T Rd Omega_d`,
`Udot = g^T(omega-v)`. The input `desired_rate_dot` is the ordinary derivative
of v's components, not transported physical angular acceleration. Existing
derivative filters approximate it; their error is a residual below.

The assumed rotational plant is

$$
J\dot\omega=\tau+\bar M+\Theta_*^{\rm T}\Phi+\delta_\tau,
\qquad J=J^{\rm T}>0\ \text{constant}.
$$

Fixed unknown Theta* represents `-omega cross (J omega)` and any additional
constant-coefficient matched moments represented by Phi. Mbar is a known nominal
aerodynamic moment canceled in the controller. Unmodeled moments and the
requested/applied torque discrepancy belong to delta_tau. Unknown independent
actuator effectiveness is not covered by this plant model.

The reference rate omega_r and its command r satisfy

$$
r=Dv+\dot v-cg,\qquad \dot\omega_r=-D\omega_r+r,
\qquad e=\omega-\omega_r,\qquad z=\omega_r-v,
\qquad \dot z=-Dz-cg,
$$

where `D = diag(d1,d2,d3)` has positive entries and c is positive. The
reference matrix is `Ar = -D`. The diagonal rates may differ. For the current
joint proof, the declared inertia uncertainty must guarantee
`S(J,D) = (JD + DJ)/2 > 0`. Configuration rejects uncertified choices; merely
checking `di > 0` is insufficient for unknown non-diagonal J. Scalar `D=aI`
is retained as a special case. See `Diagonal-Reference-Preflight.md` for the
entrywise percentage declaration, conservative certificate and required checks.

## Direct torque and matching

The implemented torque is

$$
\tau=\hat K_x^{\rm T}\omega+\hat K_r^{\rm T}r
      -\hat\Theta^{\rm T}\Phi-k_R g-\bar M,\qquad k_R>0.
$$

The attitude term `-k_R g` is outside the adaptive cancellation regressor. There
is no adaptive block multiplying the entire baseline torque. The ten features
are divided by positive configured scales:

$$
\Phi=\operatorname{diag}(s_1,\ldots,s_{10})^{-1}
[p^2,q^2,r_\omega^2,qr_\omega,pr_\omega,pq,f_1,f_2,f_3,1]^{\rm T}.
$$

Here `(p,q,r_omega)=omega`; r above denotes the reference command. All six
quadratic terms represent general non-diagonal-inertia gyro moments. The final
constant permits matched constant torque bias. QUADM/X8 set the three additional
features to zero; QRBP supplies its existing three wing-aerodynamic features.
This does not prove that all actual QRBP aerodynamics have that representation.

| Gain | Ideal constant in the proof | Fixed nominal center |
|---|---|---|
| Kx | `-D J` | `-D J0` (thus `Kx0^T = -J0 D`) |
| Kr | `J` | `J0` |
| Theta | Full gyro and represented matched-moment coefficients | Coefficients of `-omega cross (J0 omega)`; additional rows zero |

Scaled features have correspondingly scaled coefficient rows. With tildes
denoting actual minus ideal controller gains, the exact error equation is

$$
J\dot e=-JDe-k_Rg+\tilde K_x^{\rm T}\omega
                 +\tilde K_r^{\rm T}r-\tilde\Theta^{\rm T}\Phi+\delta_\tau.
$$

Even at ideal gains, attitude error forces rate error through `-k_R g`. Thus
`e=0` alone is not invariant at general attitude error. The joint proof below
establishes compatibility between rate tracking and attitude stabilization;
a rate-only exact-matching claim would be incorrect.

## Adaptive updates and projection

Each gain is its fixed nominal center plus an independently integrated offset
X_i. With gate one and leakage zero,

$$
\dot X_x=\operatorname{Proj}_x(X_x,-\gamma_x\omega e^{\rm T}),\qquad
\dot X_r=\operatorname{Proj}_r(X_r,-\gamma_r r e^{\rm T}),\qquad
\dot X_\Theta=\operatorname{Proj}_\Theta(X_\Theta,+\gamma_\Theta\Phi e^{\rm T}).
$$

Each gamma is a positive scalar. Signs follow the additive Kx/Kr and subtractive
Theta terms. Measured rate error e drives the laws directly; neither J nor an
online estimate of J enters the update.

For each block choose `0 < rho_inner < rho_outer`. Given proposed update Y,
set `h=(||X||_F^2-rho_inner^2)/(rho_outer^2-rho_inner^2)`. When both `h>0`
and `<X,Y>_F>0`, return

$$
\operatorname{Proj}(X,Y)=Y-hX\frac{\langle X,Y\rangle_F}{\|X\|_F^2};
$$

otherwise return Y. The continuous outer ball is invariant and, for an ideal
offset inside the inner ball, `<X-X*, Proj(X,Y)-Y>_F <= 0`. This is the metric
used by the scalar-gamma terms below; the earlier unknown-input-metric gap is
not imported. Ideal-gain admissibility must be justified for the vehicle and
uncertainty envelope; seed radii alone do not establish it. Conservative offline
bounds can be specified without online physical-parameter identification.

## Joint Lyapunov argument and domain

Assume exact derivatives, represented constant uncertainty, applied torque equal
to requested torque, admissible ideal gains, and continuous updates with gate
one and leakage zero. Use

$$
V=k_R U(Q)+\frac{k_R}{2c}\|z\|^2+\frac12e^{\rm T}Je
 +\frac{\|\tilde K_x\|_F^2}{2\gamma_x}
 +\frac{\|\tilde K_r\|_F^2}{2\gamma_r}
 +\frac{\|\tilde\Theta\|_F^2}{2\gamma_\Theta}.
$$

The `g^T e`, `g^T z`, and adaptive cross terms cancel:

$$
\dot V\le-\frac{k_R}{c}z^{\rm T}Dz-e^{\rm T}\frac{JD+DJ}{2}e.
$$

The offline check establishes a strictly positive lower bound on `(JD+DJ)/2`
for the declared uncertainty set. True J occurs only in the proof and mathematical
plant, not runtime adaptation.
Randomized tests check this identity using independently computed physical gyro
torque and full SPD inertia, active projection and arbitrary independent gains.

For fixed reference, the invariant set has `e=z=0` and `g=0`. Bounded smooth
moving references also require bounded v, vdot and additional matched features:
error dynamics give bounded edot, zdot; e,z are square-integrable and uniformly
continuous, hence tend to zero. Attitude kinematics give bounded gdot, hence
bounded zddot; convergence of z gives zdot tending to zero, and g tends to zero.
This does not establish convergence of adaptive gains to ideal values.

For distinct positive diagonal weights, undesired critical attitudes are
principal-axis half turns. The sufficient invariant sublevel condition

$$
V(0)<2k_R\min\{a_1+a_2,a_1+a_3,a_2+a_3\}
$$

excludes them and gives `Q -> I`, `e,z -> 0`. V contains unknown ideal-gain
errors, so verifying the condition requires offline bounds; it is not an
automatically available onboard certificate. Numerical recovery outside this
sufficient region does not enlarge the proved region. Exact half turns remain
equilibria (YAW-06). No global attitude recovery is claimed.

## Robustification and implementation limits

The optional gate multiplies gradient and leakage and ramps with `||e||` between
configured thresholds. Leakage is inward about each nominal center:
`-gamma_i gate sigma_i ||e|| X_i`. Both are disabled in supplied new-mode gains.
They alter the cancellation: leakage introduces ideal-offset-dependent terms;
a gate below one leaves cross terms. Their availability is not a robust-stability
theorem for arbitrary settings.

Derivative error delta_vdot contributes `(k_R/c) z^T delta_vdot`; applied-torque
or model residual contributes `e^T delta_tau`. Sampling, filter transients,
unrepresented aerodynamics and outer-loop coupling require further analysis
and target validation. The design assumes unsaturated actuation; users manage
saturation avoidance. There is no full-aircraft or actuator-fault claim.

## Source integration and configuration

The common implementation is
`src/acsl_flight/include/utils/flightstack_helpers/direct_geometric_mrac.hpp`.
It is integrated into QUADM MRAC_GEOMETRIC, MRAC_GEOMETRIC_2L,
MRAC_GEOMETRIC_NA_EBCI, QRBP MRAC_GEOMETRIC and X8 MRAC_GEOMETRIC.
Outer-loop architectures are retained. Old rotational adaptive/reference slots
are frozen in the new mode; two-layer translational slots after them continue
integrating. The NA_EBCI rotational add-on is excluded from the new torque because
it is outside this derivation.

All five delivered geometric gain files select `rotational_design:
"direct_mrac_v1"` and provide `DIRECT_MRAC`. Missing selection defaults to
`legacy` for old-file compatibility. Explicit legacy mode retains its structural
matching defects. The removed physical mode is rejected rather than silently
reinterpreted. Runtime mode switching is unsupported. The global build selection
is unchanged (QUADM/NMPC, lockstep).

Supplied direct-MRAC gains are **untuned engineering seeds**: the existing per-axis
reference damping diagonals for D, smallest attitude gain for c, and smallest
nominal diagonal stiffness for k_R. Adaptation rates are `[0.1,0.001,0.01]`,
feature scales one, leakage zero, gate disabled. Inner offset radii are
`[0.5*max(di)*||J0||_F, 0.5*||J0||_F, 0.1]`; outer radii are 1.5 times these.
QRBP radius seeds use its no-ZED nominal configuration. Verify actual build,
nominal centers, ideal-gain envelope, scaling, torque limits, sampling and noise
before hardware use. These are not validated tunings for every platform.

The delivered uncertainty percentage is deliberately **null** in all five files,
as requested. It must be filled before direct-MRAC initialization. Absolute
entrywise tolerances are configurable 3-by-3 nonnegative symmetric matrices;
zero means no additional absolute allowance. No test percentage is copied into
flight files. The preflight command and controller configuration use the same
production check and reject unset/inconsistent declarations. The check also
compares conservative inertia-induced ideal gain offsets with the inner
projection radii. Additional matched-moment coefficients still need a bound
within the reported remaining Theta budget.

The diagonal QUADM example has a known failed torque-clipping stress case:
with `D=diag(35,30,5.5)` and component limits of 0.08 N m, it loses tracking.
This historical result remains a failed stress test; its acceptance criteria
are unchanged. Under the agreed unsaturated design scope, it is not a mandatory
YAW-05 deployment/tuning gate. Users manage actuator feasibility and saturation
avoidance; no thrust-percentage enforcement or saturation compensation is added.

On first valid command, the reference starts at measured omega, with zero gain
offsets. Each command is followed by one integration advance. The 51 new states
use stage-dependent RK4 with held sampled inputs and substeps at most 2 ms;
outer gain balls are enforced after each substep. Accepted advance intervals are
`0 < dt <= 0.1 s`. Finite inputs and proper rotations are checked. This does not
make the continuous inequality an exact discrete-time guarantee. Filter,
outer-loop and lifecycle reactivation initialization remain YAW-04 work.

Logging adds mode, three continuous-projection flags, a discrete projection flag,
and all 48 total gain entries. Kx has torque/rate units, Kr has torque/angular-
acceleration units, and each Theta row has torque/feature units. Retain feature
scales when interpreting logs. Old physical-inertia fields are removed. Legacy
gain columns are not the active new-mode gains; use the new direct-gain columns.
The production logging backend still needs a target build and decoding check.

## Remaining shared e-modification correction

All 37 remaining production calls to the signed-Gamma helper have been migrated
to `gradientDeadZoneEMod`, with explicit gradient direction and negative leakage.
Each original gradient and regressor is preserved. This fixes 13 additional
anti-leakage sites. In particular, the two-layer Kg has a negative regressor;
its effective gradient was already negative and has not been reversed. The old
helper is retained, marked as legacy, only for source compatibility, with no
remaining production callers. This sign correction does not validate every
controller's matching equations, robustness theorem or flight behavior.

See the delivered validation report for actual-source coverage and untested
target dependencies. YAW-06 and deployment checks remain open in
`Control-Correction-TODO.md`.
