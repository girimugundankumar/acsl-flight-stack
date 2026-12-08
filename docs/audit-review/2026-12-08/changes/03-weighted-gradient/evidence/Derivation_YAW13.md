# YAW-13 — body-coordinate weighted attitude gradient

This correction applies to QUADM MRAC_GEOMETRIC, MRAC_GEOMETRIC_2L and
MRAC_GEOMETRIC_NA_EBCI, QRBP MRAC_GEOMETRIC, and X8 MRAC_GEOMETRIC. It follows
the common-frame and YAW-05/07/08 patches on base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. No gains, adaptive laws, reference
models, allocation, build selections or GitHub state are changed in this batch.
YAW-06 is an **open follow-on design task**, recorded in
[Control correction to-do](Control-Correction-TODO.md).

## 1. Frame and normalization contract

Let R and R_d map current-body and desired-frame components, respectively, into
the same gravity-aligned control frame. Define

$$
Q=R_d^{\rm T}R,\qquad
v=R^{\rm T}R_d\Omega_d,\qquad
s=\omega-v.
$$

Here Q maps current-body components into desired-frame components; omega and v
are current-body components. With the physical kinematics
$\dot R=R\widehat\omega$ and $\dot R_d=R_d\widehat\Omega_d$,

$$
\dot Q=Q\widehat s.
$$

For constant diagonal $G=\operatorname{diag}(a_1,a_2,a_3)>0$, choose

$$
U(Q)=\operatorname{tr}[G(I-Q)].
$$

The absence of a factor 1/2 is intentional: it preserves the repository's
existing error normalization and single-axis gain magnitudes.

For an arbitrary body-coordinate perturbation $\delta Q=Q\widehat\eta$,

$$
\delta U=-\operatorname{tr}(GQ\widehat\eta)
=\left[(GQ-Q^{\rm T}G)^\vee\right]^{\rm T}\eta.
$$

Therefore the body-coordinate error must be

$$
g_B(Q)=(GQ-Q^{\rm T}G)^\vee,\qquad
\dot U=g_B^{\rm T}s.
$$

These identities hold for arbitrary rotations, not merely small errors.

## 2. Previous expression and correction

The previous cross-product sum was

$$
g_D=\sum_i a_i e_i\times Qe_i=(QG-GQ^{\rm T})^\vee.
$$

It is a valid representation of the gradient for a desired-frame perturbation
$\delta Q=\widehat\xi Q$, but it was inserted directly into a body-component
angular-acceleration feedback term. The two representations satisfy

$$
g_B=Q^{\rm T}g_D.
$$

Thus the correction changes the frame of the error, not the potential or its
normalization. The shared `weightedAttitudeErrorBody()` evaluates the body
expression directly. All five affected controllers call it. The `Xi_e` member
and existing logged columns now contain g_B; their names and dimensionless
units are retained.

For isotropic G, the old and new expressions agree. They also agree for pure
rotations about each principal axis. For example,

$$
Q=R_z(\psi)\quad\Longrightarrow\quad
(g_B)_z=(a_1+a_2)\sin\psi.
$$

Consequently, pure-yaw tests and small-error tests alone can miss the defect.
The linearization at Q=I is unchanged:

$$
g_B(\exp\widehat\epsilon)
=[\operatorname{tr}(G)I-G]\epsilon+O(\|\epsilon\|^2).
$$

### Concrete counterexample

For `G=diag(2,2.4,3.5)`, `Q=Rz(1.2) Ry(-0.3) Rx(0.4)` and
`eta=(0.2,-0.7,0.5)`, the potential directional derivative is approximately
`2.7725549905`. The previous expression dotted with eta gives approximately
`2.1916822778`; the corrected expression gives the potential derivative.

There is a stronger directional example at a nonprincipal half turn:
$Q=2aa^{\rm T}-I$, $a=(1,1,1)^{\rm T}/\sqrt3$. With the same unequal weights,
g_B is nonzero and g_D=-g_B. A kinematic step along -g_D increases U, whereas
one along -g_B decreases it. This is a gradient-direction counterexample, not
a complete dynamic flight simulation.

## 3. Nominal rotational error dynamics

The corrected YAW-05 baseline already uses

$$
\tau_{\rm base}=\omega\times(J\omega)
+J[\dot\omega_{\rm ref}-K_p g_B-K_d e]
-\widehat\tau_{\rm aero},\qquad
e=\omega-\omega_{\rm ref}.
$$

For nominal inertia, exact aerodynamic cancellation, unsaturated commands and
no additional adaptive/EBCI input, it yields

$$
\dot e=-K_p g_B-K_d e.
$$

The geometric rate error s is generally **not** e. Define the reference lag
$z=\omega_{\rm ref}-v$. Then

$$
s=e+z,\qquad \dot Q=Q\widehat{e+z}.
$$

If $K_p=K_p^{\rm T}>0$, take

$$
V(Q,e)=U(Q)+\frac12e^{\rm T}K_p^{-1}e.
$$

With a residual angular-acceleration input d in the e dynamics, differentiation
gives the exact identity

$$
\dot V=-e^{\rm T}K_p^{-1}K_d e+g_B^{\rm T}z+e^{\rm T}K_p^{-1}d.
$$

The tests retain the g_B^T z term with nonzero lag. Dropping it would incorrectly
claim negative definiteness for the actual reference-model cascade. For nominal
J and an added adaptive torque, d includes $J^{-1}\tau_{\rm adaptive}$ (and any
EBCI contribution), as well as uncancelled model/disturbance/allocation effects.

All five checked-in configurations have positive diagonal Kp and Kd, so the
symmetric part of $K_p^{-1}K_d$ is positive definite. This condition must be
rechecked if general gain matrices are introduced.

## 4. A precise nominal stability statement

Assume valid SO(3) states, constant distinct positive weights, constant symmetric
positive-definite Kp, and
$\operatorname{sym}(K_p^{-1}K_d)>0$. Assume exact nominal torque cancellation,
no saturation or added adaptive/EBCI/disturbance torque, and an exactly matched
rate reference, z=0 for all time. These are ideal nominal assumptions; finite
bandwidth filters do not automatically satisfy them.

Define

$$
U_* = 2\min\{a_1+a_2,a_2+a_3,a_3+a_1\}.
$$

For any $0<c<U_*$, the set

$$
\mathcal D_c=\{(Q,e):V(Q,e)\le c\}
$$

is forward invariant, and every solution starting in it converges to (I,0).
The equilibrium (I,0) is locally asymptotically stable.

Proof: U is nonnegative and vanishes only at I. The assumed gain condition and
z=d=0 give $\dot V=-e^{\rm T}K_p^{-1}K_d e\le0$, proving invariance. The sublevel
set is compact because SO(3) is compact and the quadratic velocity term bounds
e. On the zero-derivative set e=0; remaining there requires
$\dot e=-K_p g_B=0$, hence g_B=0. For distinct positive diagonal weights, the
critical rotations are I and the three principal-axis half turns. Their
potential values are respectively 0 and $2(a_2+a_3)$, $2(a_1+a_3)$,
$2(a_1+a_2)$. The latter lie outside D_c. LaSalle's invariance principle therefore
gives convergence to (I,0), and local positive definiteness gives stability.

This statement also applies to ideal matched moving references because the
error dynamics above are autonomous in (Q,e). It does **not** prove the full
filtered adaptive implementation stable, nor certify the stated region for an
aircraft subject to actuator limits. For QUADM/QRBP default weights U_*=8.8;
the X8 and two QUADM variant weights used here also give U_*=8.8.

## 5. What remains for the adaptive proof

The current source forms its adaptive signal as `e.transpose()*P_rot*B_rot`,
with `B_rot=I`, and obtains P_rot from the reference matrix `-Kp_omega_ref`.
That signal must be reconciled with the full intended matching equations and
Lyapunov function. It cannot be declared consistent merely because g_B is now
correct: the nominal energy above pairs a residual body torque with
$e^{\rm T}K_p^{-1}J^{-1}$, while an e-only quadratic candidate leaves an
attitude/rate cross term.

For example, for $V_e=e^{\rm T}Pe$ and the nominal baseline,

$$
\dot V_e=-e^{\rm T}(K_d^{\rm T}P+PK_d)e
-2e^{\rm T}PK_p g_B+2e^{\rm T}PJ^{-1}\tau_{\rm adaptive}.
$$

The attitude cross term and actual input map cannot be omitted. A complete
proof may use a different parameterization, a composite error, or another
Lyapunov function; the expression above does not disprove every such design.
No adaptive update, projection or robustification was changed in this patch.
Proof reconciliation remains an explicit open part of YAW-05.

## 6. YAW-06 status

The corrected gradient still vanishes at principal-axis half turns. With equal
weights the half-turn critical set is larger. YAW-06 remains open: define the
required recovery envelope and select a justified large-error strategy after
settling the MRAC error/matching equations. A smooth reference governor can help
with commanded maneuvers, but it does not remove the undesired equilibria for
arbitrary actual initial attitudes. No hybrid switching law is introduced here.

## 7. Validation and scope

`test_attitude_commands.cpp` adds 2,000 randomized potential-derivative, frame
transport, global-world-rotation and isotropic-normalization cases, plus the
nonprincipal half-turn counterexample. `test_controller_yaw.cpp` evaluates the
actual production gradient and energy balance in each affected controller,
including nonzero reference lag and independent measured/desired rotations.
It also checks unchanged single-axis normalization and the retained principal
half-turn equilibria.

Run:

```bash
python3 src/acsl_flight/test/run_yaw_controller_tests.py --only MRAC_GEOMETRIC
ASAN_OPTIONS=detect_leaks=0 python3 src/acsl_flight/test/run_yaw_controller_tests.py --only MRAC_GEOMETRIC --sanitize
```

The runner compiles actual controller sources/gains and normal-flight polynomial
trajectory code with test-only public access and no-op logging. It calls selected
methods; it does not integrate a complete adaptive flight. ROS/PX4, SIL/HIL,
actuator and flight validation remain outstanding. Leak detection is disabled in
the sanitizer command because of this execution environment's ptrace limitation.

## Primary reference

T. Lee, *Robust Adaptive Geometric Tracking Controls on SO(3) with an Application
to the Attitude Dynamics of a Quadrotor UAV*, arXiv:1108.6031, Proposition 1,
equations (8)–(11), provides the weighted potential and body-coordinate error
with a factor 1/2. This implementation uses twice that normalization, matching
its existing gains. That paper uses a different adaptive design and is not a
proof of the repository's MRAC implementation. The error dynamics and nominal
sublevel-set argument above are derived for the code inspected here.

[Primary paper](https://arxiv.org/pdf/1108.6031)
