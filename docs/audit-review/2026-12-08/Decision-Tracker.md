# Giri’s review and implementation tracker

Implementation destination: `girimugundankumar/acsl-flight-stack:dev`.
No messages have been sent and no external issues/assignments have been created.
The reviewer name records Andrea’s requested handoff, not an external assignment.

For each item, replace Pending with **accept / adapt / reject / defer**, record
the reason, and link actual implementation and validation commits. Preserve
stage IDs in commit messages, for example:
`fix(control): adapt snapshot acquisition (YAW-01, YAW-09; review 01-common-frame)`.
A reviewed patch, an implemented patch, and target validation are distinct states.

| Stage | Requested review / implementation | Decision | Implementation commit | Destination tests |
| --- | --- | --- | --- | --- |
| [01-common-frame](changes/01-common-frame/README.md) | Retained foundation; adapt normal-node wiring. | Pending Giri review | — | — |
| [02-yaw-05-08](changes/02-yaw-05-08/README.md) | Euler fixes retained; later stages supersede parts of geometric rotation. | Pending Giri review | — | — |
| [03-weighted-gradient](changes/03-weighted-gradient/README.md) | Retained in final geometric reference; corresponding target controllers are absent. | Pending Giri review | — | — |
| [04-section6-leakage](changes/04-section6-leakage/README.md) | Sign correction retained; matching diagnosis remains relevant to legacy laws. | Pending Giri review | — | — |
| [05-inertia-experiment](changes/05-inertia-experiment/README.md) | Archive only; verify supersession, do not implement. | Superseded — retained for traceability | — | — |
| [06-direct-mrac](changes/06-direct-mrac/README.md) | Direct controller-gain design retained; scalar reference superseded in stage 07. | Pending Giri review | — | — |
| [07-diagonal-reference](changes/07-diagonal-reference/README.md) | Retained final rotational reference; justified uncertainty declarations still required. | Pending Giri review | — | — |
| [08-stage-integration](changes/08-stage-integration/README.md) | Retained numerical correction; additional target controllers require their own audit. | Pending Giri review | — | — |
| [09-yaw04-startup](changes/09-yaw04-startup/README.md) | Latest startup correction; target review must include observer/hybrid reset states. | Pending Giri review | — | — |
| [10-fs003-packing](changes/10-fs003-packing/README.md) | Confirmed target MRAC_PID dimension mismatch; review the 208-entry proposal and regression. | Pending Giri review | — | Host candidate results in [validation](changes/10-fs003-packing/Validation.md); implemented-destination validation pending |
| [11-fs002-yaw-filter](changes/11-fs002-yaw-filter/README.md) | Correct biplane yaw-acceleration derivative mapping and initialize filter working values; preserve separate FS-003/006/007 scope. | Pending Giri review | — | Host candidate results in [validation](changes/11-fs002-yaw-filter/Validation.md); implemented-destination validation pending |
| [12-fs039-adaptation-profile](changes/12-fs039-adaptation-profile/README.md) | Label the shipped QRBP MRAC_PID baseline and record effective gains with each comparison. | Pending Giri review | — | [Host profile comparison and manifest checks](changes/12-fs039-adaptation-profile/Validation.md). Destination run record pending. |
| [13-fs038-observer](changes/13-fs038-observer/README.md) | Confirm the intended monitoring role of both QRBP observers and review the controller description. Record a separate design decision if estimated-state feedback is required. | Pending Giri review | — | [Paired controller tests and production log checks](changes/13-fs038-observer/Validation.md). Independent estimation accuracy and closed-loop target validation remain open. |
| [15-fs026-command-filters](changes/15-fs026-command-filters/README.md) | Giri, did you intend the QUADM adaptive backstepping controller to apply a low-frequency gain of 0.5 to the force derivative and 0.1 to the desired angular acceleration, each relative to its ideal derivative? Please confirm each factor separately and give the design rationale for any intentional attenuation. Decide which rotation, rate and acceleration the backstepping law tracks. Define acceptable derivative errors for that design. | Open for design decision | PR #6 `f9e3fab` evaluated | Moving-reference startup, settled ramps and 5/10 ms host replays in both modes. |

## Suggested implementation order on dev

1. Reconcile controller/platform inventory and preserve the observer/hybrid work.
2. Review common-frame acquisition, coherent snapshots and normal activation.
3. Correct verified current Euler/quaternion/packing defects, including the
   additional QRBP PID/MRAC_PID/MRAC_HYBRID paths that were not in the reference tests.
4. Adapt signed leakage and RK-stage recomputation to every retained target
   controller and its actual integrated state, including observer/reset states.
5. Adapt YAW-04 initial conditions and exception behavior; preserve early
   settling and configurable arming/control-start times.
6. Review direct geometric-MRAC design only for controllers/platforms Giri
   elects to add or port. Its reference gain files are not target flight gains.
7. Run production builds and target/bench/SIL/HIL checks before claiming
   destination validation. Keep YAW-06, YAW-14 and other open derivations visible.

Do not infer a target fix from an old “absent on source base” or “scaffolding”
status. Follow the destination issue register and record fresh evidence.
