# Diagonal direct-MRAC reference and preflight consistency

Scope: local `andrealaffly/ACSL-flightstack-winged` revision, December 8, 2026.
No GitHub push. This extends direct geometric MRAC without introducing an online
inertia estimate. Kx, Kr and Theta remain independently adapted controller gains.

## Parameters to set before flight

All five geometric gain files retain `rotational_design: "direct_mrac_v1"`.
Their `DIRECT_MRAC` block now contains, for example:

```json
{
  "reference_decay": [35.0, 30.0, 5.5],
  "inertia_uncertainty": {
    "entrywise_percent": null,
    "absolute_tolerance_kg_m2": [
      [0.0, 0.0, 0.0],
      [0.0, 0.0, 0.0],
      [0.0, 0.0, 0.0]
    ]
  }
}
```

This is a fragment, not a complete replacement gain file. The rates are the
positive diagonal of `-A_ref`, in 1/s. The uncertainty percentage is deliberately
unset at the user's request. Fill it with a justified percentage before flight;
for example, the numeric value 10 means ten percent, not a fraction of 0.10.
Ten percent is used only in temporary test configurations and is **not** a
declared uncertainty bound for any aircraft.

The declaration means, entry by entry,

$$
|J_{ij}-J_{0,ij}|\le W_{ij},\qquad
W_{ij}=\frac{p}{100}|J_{0,ij}|+T_{ij}.
$$

Here p is `entrywise_percent`, T is `absolute_tolerance_kg_m2`, and J0 is the
nominal inertia in the compiled platform header. Percentages are relative to
nominal entry magnitudes, including negative products of inertia. T must be a
finite, symmetric, nonnegative 3-by-3 matrix. Its units are kg m^2. Zero T is an
explicit zero-additional-allowance assumption. For a nominally zero entry, zero
T declares that entry exactly zero; set a positive absolute tolerance if it may
vary. Bounds apply to the complete symmetric inertia matrix, not just its diagonal.

The nominal matrix and uncertainty declaration must correspond to the same
vehicle, payload, center of mass and body axes. Hardware configuration changes
require updating the declaration/platform constants, rerunning the checker and
rebuilding the target. The program cannot verify the empirical truth of a bound.

## Check used offline and during controller initialization

For the symmetric nonnegative envelope W,

$$
\|J-J_0\|_2\le\|W\|_2=\varepsilon.
$$

The check uses the spectral norm, not the largest entry or an elementwise
percentage of only the diagonal. It verifies finite positive diagonal reference
rates, nominal SPD inertia and valid adaptive/projection settings, then requires

$$
m_J=\lambda_{\min}(J_0)-\varepsilon>0,
\qquad
m_D=\lambda_{\min}\!\left(\frac{J_0D+DJ_0}{2}\right)
           -\varepsilon\max_i d_i>0.
$$

Small scale-dependent floating-point margins are also required: 64 machine
epsilons times `||J0||_F`, and that quantity times `max(di)`, respectively.
The resulting guarantee is `J >= m_J I` and `(JD+DJ)/2 >= m_D I` for the
declared set. This spectral-ball certificate is conservative: rejection does
not prove an actual vehicle unstable. It means this implemented sufficient
certificate has not established the requested guarantee. Bounds or gains are
never reduced automatically to force a pass.

The same check calculates conservative Frobenius bounds on the inertia-induced
ideal controller-gain offsets:

$$
\|\Delta K_x^*\|_F\le\|D\|_F\varepsilon,\qquad
\|\Delta K_r^*\|_F\le\sqrt3\varepsilon,\qquad
\|\Delta\Theta^*_{\rm gyro}\|_F\le\sqrt3\|L\|_F\varepsilon.
$$

L is the linear map from an orthonormal six-component symmetric-inertia basis
to the scaled gyroscopic coefficient matrix. Its Frobenius norm upper-bounds
its induced norm. Feature scales are included. Each bound must fit its configured
inner projection radius. The report gives the remaining Theta budget after this
gyro bound. Additional matched torque coefficients require a separately justified
bound within that budget; the checker does not infer an aerodynamic uncertainty
bound from an inertia percentage.

Missing/null percentage, malformed tolerances, nonfinite/negative values,
nonpositive reference rates, failed matrix margins and insufficient projection
radii cause failure. A zero percentage is accepted only as an explicit declared
zero relative uncertainty; any absolute tolerances still apply. Old scalar
`reference_decay` JSON values remain readable as three equal rates, but they do
not bypass the mandatory uncertainty declaration.

## Mathematical changes

The torque architecture and adaptive gradient/projection laws remain direct
MRAC. With `D=diag(di)`,

$$
r=Dv+\dot v-cg,\qquad \dot\omega_r=-D\omega_r+r,
\qquad K_x^{*\mathrm T}=-JD,\qquad K_r^{*\mathrm T}=J.
$$

The code initializes `Kx0=-D J0`, because torque uses `Kx^T omega`. Reversing
this order is incorrect for noncommuting J0,D. No online constraint enforces
`Kx=-D Kr`; both matrices evolve independently and can be nonsymmetric.

The existing joint Lyapunov candidate now yields

$$
\dot V\le-\frac{k_R}{c}z^{\rm T}Dz
           -e^{\rm T}\frac{JD+DJ}{2}e
\le-\frac{k_R}{c}\min_i d_i\|z\|^2-m_D\|e\|^2.
$$

The same conditional attitude sublevel conclusion follows under the assumptions
in `Direct-Geometric-MRAC.md`. The scalar case is recovered when all rates are
equal. Positivity of D and J alone is insufficient: for
`J=[[1,.9,0],[.9,1,0],[0,0,1]]` and `D=diag(1,10,2)`, J is SPD but
`(JD+DJ)/2` has a negative eigenvalue. A regression rejects this example.

## Run the check

From the repository root, after setting the selected gain file's uncertainty:

```bash
python src/acsl_flight/test/check_direct_mrac_preflight.py --platform quadm --gains src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json
```

With no platform/file arguments, all five delivered configurations are checked;
each must have its bound set for the aggregate result to pass. `--platform quadm`
alone checks all three QUADM variants. Add `--boost-include /path/containing/boost`
if Boost headers are not installed system-wide. The program compiles the actual
production helper and platform constants using C++17, repository Eigen/JSON and
Boost headers, without ROS or an aircraft connection. It changes no configuration.

The output is JSON with the selected file, compiled nominal inertia, reference
rates, uncertainty declaration, numeric margins, gain bounds and remaining Theta
budget. QRBP also reports the compiled `ZEDF9P` choice. Exit status is zero only
if every selected check passes; unset or inconsistent configurations return
nonzero. Controller initialization repeats the same production check using its
own compiled nominal matrix, so a stale standalone report cannot bypass it.
The current global QUADM/NMPC lockstep build selection is unchanged; this gate
applies when a direct geometric MRAC controller is instantiated.

## Limits and open preflight work

A pass establishes the stated inertia/reference/projection consistency only.
It is not aircraft certification or an automatic authorization to fly. The
continuous proof also assumes admissible additional matched coefficients,
exact derivative signals, no unmodeled applied-torque discrepancy, and the
documented gate/leakage settings. Noisy filters, sampled execution, outer-loop
coupling, target timing, PX4 behavior and actual flight performance still need
their separate validation. Saturation avoidance belongs to users under the
agreed unsaturated-actuation design scope; no thrust percentage is enforced.

The inherited diagonal reference-rate seeds are:

| Geometric implementation | D diagonal (1/s) |
|---|---|
| QUADM | 35, 30, 5.5 |
| QUADM 2L | 35, 30, 30 |
| QUADM NA_EBCI | 35, 30, 30 |
| QRBP | 6.3, 5.4, 0.99 |
| X8 | 28, 24, 24 |

These recover the existing per-axis reference damping values instead of
collapsing them to their largest entry. They are not newly optimized tunings.
The QUADM rotational-only torque-box stress run with +/-0.08 N m component limits
loses tracking (approximately 139 degrees error at 30 s). This remains historical
failed-test evidence, not a required controller-redesign or deployment gate under
the agreed unsaturated design scope. The unsaturated adaptive cases meet their
test thresholds. YAW-06's exact half-turn equilibrium remains unchanged and open.
