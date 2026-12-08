# FS-038 — What the QRBP adaptive observers contribute to control

**Giri’s QRBP `MRAC_OBSERVER` runs two translational observers. Both produce estimates for logging. The outer loop uses the vehicle’s measured position and velocity for feedback.** Perturbing either estimate in the host test changed its dynamics and its log columns. The commanded force, torque, total thrust and four motor outputs matched the baseline through every subsequent sample. [Host validation](Validation.md)

Reviewed destination `girimugundankumar/acsl-flight-stack:dev` at `807b4ec36055b924f6d6a0d0d360721eb1dd2269`. PR #5 and Andrea’s handoff branch both pointed to `9232f9238c18fd60e043e879b32365162fb1186c` at review time. The destination and handoff had the same `src` tree. The earlier scaffolding finding applies to the historical `andrealaffly/ACSL-flightstack-winged` audit. **Destination disposition is open for Giri’s review.**

## Trace through one controller cycle

| Point in the cycle | Destination behavior |
| --- | --- |
| Selection and construction | The checked-in selector instantiates QRBP `mrac_observer`. Its constructor reads the observer JSON, zeros the integrator array and seeds five adaptive-gain blocks. [Selector][selector] · [Constructor and parameters][params] · [Gain initialization][init] |
| First `update()` | The control node passes vehicle position, velocity, attitude and angular rate. Both six-state estimates start at the full measured position and velocity. The two-layer transient starts at zero. Agreement with the first measured sample follows from this initialization. [Node interface][node] · [First update][update] |
| Translational control | Tracking error is formed from `cim.x_tran - csm.x_tran_ref`. The baseline feedback, adaptive update and adaptive force use the measured state. They produce the inertial force command `cim.mu_tran_I` before the observers run. [Translational control][control] · [Execution order][run] |
| Observer dynamics | Both observers receive the force command and the measured output. With the shipped $C=[\,0_{3\times3}\quad I_3\,]$, that output is velocity. Each estimate enters its own output error and gain laws. The two-layer implementation also forms $\nu=x-\hat{x}_{2L}-\eta$ and uses $C\nu$ in its innovation and gain updates. Its homogeneous transient $\dot\eta=A_{\rm tran}\eta$ stays zero from the shipped zero initial state. [Observer equations][equations] · [Output matrix][output] |
| Attitude, torque and motors | The force supplies the thrust magnitude and desired attitude. The inner loop uses measured attitude and body rate, the reference model and fixed command filters. It produces torque and feeds the four-channel mixer. The JSON reads for `use_mrao` and `use_2lmrao` are commented out. The source comments mention MRAD and two-layer MRAD. The adaptive differentiator method `differentiate_innerloop_cmd()` has a declaration only. [Feedback flags][params] · [Command filters][filters] · [Torque and mixer][torque] · [Differentiator declaration][diff] |
| Integration and logging | The stepper advances the packed state. The logger then writes the observer members sampled at the start of that step and the projection flags computed during it. The next `update()` unpacks the advanced estimates. Six legacy header fields containing `vx`, `vy`, or `vz` carry a position label and `[m]`. They contain velocity in m/s (FS-035). [Pack and unpack][pack] · [Execution order][run] · [Log headers][headers] · [Logged values][logging] |

## Packed observer state and shipped gains

The controller occupies indices 0–201. The remaining 69 entries complete the 271-entry layout. The host test checked the eight observer blocks against both the unpacked values and the derivative array. [Layout][pack] · [Packing helpers][helpers]

| Zero-based indices, inclusive | Contents |
| --- | --- |
| 202–207 | MRAO position and velocity estimate |
| 208–213 | Two-layer MRAO position and velocity estimate |
| 214–219 | Two-layer transient $\eta$ |
| 220–228, 229–237 | $\hat K_y$ for MRAO and two-layer MRAO, respectively |
| 238–249, 250–261 | $\hat\Theta$ for MRAO and two-layer MRAO, respectively |
| 262–270 | Two-layer transient gain $\hat K_{g,y}$ |

The shipped observer profile enables the $K_y$ update in both observers and the additional $K_{g,y}$ update in the two-layer observer. Both $\Theta$ blocks start at zero and have zero adaptation gain. The paired tests detected changes in the enabled gain derivatives under excitation. [Shipped gains][gains] · [Host validation](Validation.md)

**Related FS-028 finding.** Projection acts on each whole gain matrix, flattened into a vector. The configured initial $K_y$ has squared Frobenius norm 113,427.72 against a squared outer radius of 40,050. For $K_{g,y}$ the corresponding values are 240,420.99 and 122,700. Both distinct initial matrices are already outside their configured outer balls. The helper modifies outward derivatives and the constructor copies the seeds directly. The intended gain bounds require a separate disposition under FS-028. [Gain seeds and limits][gains] · [Projection helper][projection]

## Proposed disposition

The [proposed patch](proposed.patch) documents measured-state feedback, both observer outputs and the fixed inner-loop filters in the destination README and controller comments. Giri can accept that description if the intended use is to compare estimates in parallel. If observer-based control is intended, the open design decision is which estimate and which state components should drive feedback. That choice needs independent estimation-error evidence and closed-loop validation. The paired test establishes the current signal paths.

[selector]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/config/global_config.hpp#L77-L130
[node]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/control.cpp#L322-L354
[params]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L62-L166
[init]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L171-L233
[update]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L256-L317
[control]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L458-L562
[run]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L883-L924
[equations]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L765-L872
[output]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json#L250-L269
[filters]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L567-L635
[torque]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L638-L761
[diff]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.hpp#L177-L187
[pack]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L322-L386
[headers]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L230-L255
[logging]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER_logger.cpp#L523-L549
[helpers]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L450-L469
[gains]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json#L303-L358
[projection]: https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L127-L217
