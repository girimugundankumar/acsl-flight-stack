# FS-026 · Command-filter scale and consistency

**Disposition on December 8, 2026 — confirmed on the QUADM backstepping implementation in PR #6, open for a design decision.** During a changing lateral force command, the angular velocity supplied to the inner loop can differ from the angular velocity of its own desired rotation. Even with a constant vertical force, a changing yaw rate exposes a second discrepancy in angular acceleration. Both constrained and unconstrained modes take the same command-generation path. The review commit contains the measurements and tests. [Controller source at the PR revision](https://github.com/andrealaffly/acsl-flight-stack-Audit20261208/blob/f9e3fabe5387dbd4899353934097ec25c736a286/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L519-L622)

## Question for Giri

Giri, did you intend the QUADM adaptive backstepping controller to apply a low-frequency gain of 0.5 to the force derivative and 0.1 to the desired angular acceleration, each relative to its ideal derivative? Please confirm each factor separately and give the design rationale for any intentional attenuation.

## What reaches the backstepping law

The outer loop supplies the inertial force command $\mu$. The controller sets $T=\|\mu\|$ and $b_{3d}=-\mu/T$, then builds $R_d$ from this axis and the commanded heading. Its attitude-derivative calculation uses the force-filter output $v_\mu$ in the expression for the derivative of $b_{3d}$. On a smooth trajectory with nonzero force and a well-defined heading triad, the resulting error is

$$
\widehat{\dot b}_{3d}-\dot b_{3d} =
-\frac{I-b_{3d}b_{3d}^{\rm T}}{\|\mu\|}(v_\mu-\dot\mu).
$$

Only the transverse force-rate error changes the thrust-axis rate. A hover or a change limited to force magnitude can therefore miss the defect. The controller forms $\widehat\Omega_d=(R_d^{\rm T}\widehat{\dot R}_d)^\vee$, filters its components in the desired frame, and transports the resulting acceleration into the body-frame virtual-rate derivative. The transport in PR #6 preserves the discrepancy already present at its input. [Force, rate and acceleration assignments](https://github.com/andrealaffly/acsl-flight-stack-Audit20261208/blob/f9e3fabe5387dbd4899353934097ec25c736a286/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L540-L622)

From the loaded matrices, the continuous transfer functions from input to derivative estimate are

$$
H_\mu(s)=\frac{800s}{s^2+72s+1600},
\qquad H_\Omega(s)=\frac{250s}{s^2+50s+2500}.
$$

The settled output for a unit ramp is $H'(0)=-CA^{-2}B$ when $H(0)=0$. This gives 0.5 for force and 0.1 for angular rate. The following gain and phase values compare each filter with an ideal derivative of **its own input**. Heading rate also enters analytically, so the two factors cannot generally be multiplied to describe the complete maneuver. [PR #6 gain profile](https://github.com/andrealaffly/acsl-flight-stack-Audit20261208/blob/f9e3fabe5387dbd4899353934097ec25c736a286/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json#L93-L123)

| Frequency | Force derivative gain | Force derivative phase | Angular acceleration gain | Angular acceleration phase |
| --- | ---: | ---: | ---: | ---: |
| Low-frequency limit | 0.500 | 0° | 0.100 | 0° |
| 0.5 Hz | 0.498 | −8.10° | 0.100 | −3.61° |
| 1 Hz | 0.492 | −16.17° | 0.101 | −7.28° |
| 5 Hz | 0.341 | −74.84° | 0.115 | −46.07° |

## Controller evidence

| Host case | Reference value | Output from PR #6 |
| --- | --- | --- |
| Settled lateral ramp, $\mu(t)=(t,0,-10)$ N, zero heading, evaluated at $t=0$ | $R_d=R_y(-\arctan(t/10))$. Pitch rate is −0.100 rad/s. | −0.050 rad/s |
| Constant vertical force, $\psi(t)=t^2/2$, exact tracking at $t=0$ | Yaw acceleration is +1 rad/s². The nominal yaw moment is +0.01061757 N·m. | +0.100 rad/s² and +0.001061757 N·m |
| First public run on a curved reference | Nonzero force and desired rate, both filters seeded at equilibrium for their initial inputs | 12.6494 N and 0.299994 rad/s. Both derivative outputs were zero. |
| 0.5 Hz lateral measurement replay at 10 ms, complete controller path | Centered differences of the commanded $R_d$ and of the rate supplied to the second filter | Relative RMS errors of 50.8% in $\widehat{\dot R}_d$ and 89.9% in $\widehat{\dot\Omega}_d$ |

The ramp cases use exact settled filter states to isolate the command generator. The replay uses the normal public controller entry points and lets all filter and adaptive states evolve. In the replay the ideal thrust at the desired attitude, $-T R_de_3$, reproduced the raw force to floating-point precision. Flight data would be needed to identify the physical thrust and body-axis response. [Test procedure and results](Validation.md) · [Host output](evidence/host.txt)

## Scope of the 0.15 finding

| Source and path | Angle or force derivative ratio | Rate-to-acceleration ratio | Scope |
| --- | ---: | ---: | --- |
| QUADM backstepping JSON, PR #6 and winged reference | 0.5 | 0.1 | Actual values used in the controller tests |
| QRBP and QUADM fixed roll/pitch/yaw filter definitions, PR #6 checkout | 1 | 0.15 | QRBP controllers use these fixed coefficients on the destination. QUADM backstepping loads its own JSON. |
| QUADM geometric MRAC, two-layer and NA-EBCI variants, QRBP and X8 geometric MRAC, winged reference JSON | 1 | 0.15 | Coefficients from five profiles. In the inspected QUADM geometric MRAC path, the desired attitude uses raw force and its derivative uses the filtered rate. |
| ROSTESTDRONE fixed roll/pitch filter definitions, destination | 1 | 0.2 | Separate platform profile |
| QUADM NMPC_HYBRID, winged reference | 1, relative to low-pass force | — | Filtered force direction and raw force magnitude |

For the hybrid profile, $C_{LP}A=C_{\dot\mu}$ and $C_{LP}B=0$. Its derivative output is the derivative of the low-pass force that defines its desired thrust direction. Its ideal commanded vector is $\|\mu\|\mu_f/\|\mu_f\|$. For a lateral step from $(0,0,-10)$ to $(2,0,-10)$ N, the angle between that vector and the raw command is 11.31° initially, 4.10° at 50 ms and 0.56° at 100 ms. This is a calculation from the reference filter and force mapping. The hybrid controller is a different implementation from PR #6. [Hybrid mapping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/quadm/control_algorithms/NMPC_HYBRID/NMPC_HYBRID_TD.cpp#L971-L1029) · [QUADM geometric MRAC mapping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L441-L540) · [Profile inventory](evidence/profiles.json)

## Design decision and closure

For QUADM adaptive backstepping, the recommended design is to generate one smooth desired rotation and derive its angular rate and acceleration from that same rotation. If smoothing the force changes the desired thrust direction, specify which force vector the outer loop should expect at ideal attitude tracking. Raising both derivative gains to one would correct the settled-ramp scales, while finite-frequency lag would still produce inconsistent derivatives of a raw-force attitude.

If the attenuated signals are intentional, define them as approximate feedforward. The backstepping analysis then needs bounds on the rate and acceleration discrepancies over the intended command envelope, including their contribution to the virtual-rate derivative and, in constrained mode, to the barrier derivative. A nominal torque test that injects an exact angular acceleration downstream of the filter addresses the separate YAW-14 torque question.

Close FS-026 for a particular controller when its reference definition, startup behavior and intended operating envelope are documented, and the ramp, sinusoidal and startup tests meet the corresponding error bounds. The broader issue also requires a disposition for each retained command path. YAW-04 governs startup, FS-007 covers cascade ordering, and FS-017/YAW-07 cover force/heading degeneracy. These tests use regular attitudes, nonzero force and prescribed measurements. Target timing, SIL/HIL maneuver data and physical thrust-direction validation remain open.
