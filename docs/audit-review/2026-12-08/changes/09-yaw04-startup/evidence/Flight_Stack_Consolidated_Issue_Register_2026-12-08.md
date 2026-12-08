# Consolidated flight-stack issue register

**Repository:** `andrealaffly/ACSL-flightstack-winged` only.
**Consolidated:** December 8, 2026.
**Basis:** supplied December 8 yaw audit, saved Batch 7 audit revision 6 (December 5), FS-006 source correction/host validation, and YAW-04 controller-initialization correction on that delivered baseline.
**Scope of this revision:** YAW-04 initialization correction, host regression tests, preserved configurable preflight settling, and Git-traceable audit delivery. No production ROS/PX4 build, target execution, SIL/HIL, flight or GitHub push.

## Authority and interpretation

This register preserves all **43 FS IDs and 14 top-level YAW IDs**. These are 57 source records, **not 57 independent open issues**: the cross-references identify overlap. YAW-05 subitems are tracked explicitly below. No exact unique-open-issue count is asserted because several records combine implementation, configuration, theory and target-validation tasks.

The December 8 yaw audit reports work against base `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. Batch 7 retains source findings from `60493176743d11c6d3ac034a22b61492efa8699e`. Newer reported corrections take precedence within their stated coverage. Older findings without newer closure evidence remain open **in the records**, not newly confirmed defects in current GitHub HEAD.

“Implemented” means the supplied audit reports a source correction and its stated tests. It does not mean every platform/path or deployed target has been verified. “Resolved in delivered documentation” is limited to the delivered package.

## Agreed control-design scope

The user designs controllers **without control-saturation limits**. Users take responsibility for vehicle sizing, reference trajectories and avoiding saturation. Accordingly:

- No 50% motor-thrust requirement, other percentage limit, thrust-margin enforcement, saturation compensation or actuator-feasibility certification is assigned to this software backlog.
- The failed artificial torque-box stress case remains historical evidence about that test. It is not a mandatory controller-redesign or deployment-closure gate in this register; removing the gate does not convert the failed test into a pass.
- Unsaturated actuation remains an explicit assumption of the control analysis.
- Finite-value checks, correct command conversion, state/arming semantics, mathematical command degeneracies and solver numerical failures remain legitimate software issues.
- Inertia-uncertainty percentages, positive-definite inertia/damping conditions and adaptive-gain bounds are **not thrust percentages**. They remain part of the direct-MRAC model/configuration contract; no uncertainty values are invented here.
- Existing optimizer constraints are not removed by this documentation task. FS-030 is a conditional formulation-consistency review; it does not authorize adding actuator limits.

## Suggested work sequence

1. **Numerical foundation — FS-006 source correction delivered.** Remaining work is target timing/build/SIL/HIL validation and separate FS-025/028 analysis. Current QUADM PID ordering is corrected; historical FS-002/003 implementations are absent from this base.
2. **Command consistency — FS-026**, with YAW-07/FS-017: resolve remaining filter-scale and dynamic inconsistencies. YAW-04 startup source changes are delivered; target startup-transient validation remains pending.
3. **Remaining control derivations — YAW-14, YAW-05d, FS-032**: geometric backstepping and other controller-family matching/robustness.
4. **Large-error recovery — YAW-06**: specify and justify recovery from half-turn and combined-rotation errors, building on the corrected gradient.
5. **Normal-path integration and evidence — YAW-01/02/03/09/10/11/12**, together with sensor, trajectory, solver and provenance fixes as appropriate to the tested platform.

This is an ordering recommendation, not a change to the severity of sensor or execution faults. Read the relevant delivered source before implementing each older finding.

## FS-006 implementation update

The source base was fetched and matched the earlier delivery's pinned commit
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`; its cumulative diagonal direct-MRAC
patch was applied before this correction. The changes affect 34 files in this
batch. No flight gains, global build selector or actuator-limit logic changed.

- 12 actual controller implementations compiled and passed normal-mode integration tests, including direct and legacy modes for five geometric implementations (17 cases).
- NMPC and NMPC_HYBRID also passed tests compiled for the lockstep trajectory path. This is not end-to-end SIL/HIL or service validation.
- All nine existing actual-controller yaw regression cases passed (17,579 checks), plus the attitude-command, leakage and direct-MRAC math suites.
- Analytic smooth-filter error ratios under step halving were approximately 16 for RK4 and 32 for Cash–Karp; standalone NMPC's held-error integral passed its exact constant-RHS check.
- Undefined-behavior-sanitized QUADM PID, geometric MRAC (direct/legacy) and NMPC_HYBRID cases passed. An intentionally restored cached RHS was rejected by the new regression.
- Stage evaluations preserve committed state, output and held time; optimizer/reset operations remain outside the RHS. The independent direct rotational helper remains once-per-tick with its original held input.
- Production ROS/PX4 build, middleware execution, target timing/stack use, SIL/HIL and flight remain untested. RK convergence does not establish discrete projection bounds or sampled closed-loop stability.

See `Validation_FS006.md` and `Change_Inventory_FS006.md` in the accompanying
FS-006 package for exact commands, scope and patch-application evidence. The
FS-006 audit was separate from the repository payload. This YAW-04 revision adds the current register to the repository for GitHub traceability.

## YAW-04 implementation update

The source changes build on local delivery baseline
`bf4f529a7ba2374c07ba2af94564676c099db2e1`, which contains the cumulative
FS-006 correction on upstream `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.
The local baseline is a delivery checkpoint, not an upstream GitHub commit.

- Early Vicon/PX4 acquisition, reference capture, and the configurable 5 s arm / 10 s control-start defaults are unchanged. Arming does not reset measurement filters or the captured frame.
- First controller calculation initializes reference models from the latest accepted measurement and differentiators from their actual initial command. Zero adaptive corrections and integrals are defined explicitly. Subsequent calls retain evolved states.
- Hybrid NMPC now seeds its force filter from the first computed force, not an assumed hover force. Direct MRAC initialization is retained; legacy reference-state initialization is completed.
- Controller exceptions inhibit publication through the existing abort/failed-step paths. A new mission requires a new instance; no in-place reset or automatic rearming is added.
- Source, test, and documentation paths are listed in [Change-Inventory.md](Change-Inventory.md). Exact host test commands, results and limitations are in [Validation.md](Validation.md). Reviewable incremental and cumulative patches accompany the package.
- No flight gains, build selections, arming/start values, or actuator-limit logic are changed. This does not close filter scaling, backstepping matching, solver deadlines, packet parsing, PX4 acknowledgement, or target validation issues.

## Complete FS register

| ID | Status | Issue | Remaining action / disposition | Cross-reference |
|---|---|---|---|---|
| FS-001 | Implemented on current paths; target validation pending | Quaternion component assignment | The four current affected implementations (QRBP PID_OMEGA/MRAC_OMEGA/MRAC_OBSERVER and QUADM PID) pass the earlier actual-update quaternion regressions. The other two historical paths, QRBP PID and MRAC_PID, are absent from source base 8fabec3. No repair or biplane-conversion validation is claimed for those absent paths. | YAW-08 |
| FS-002 | Historical; affected implementation absent | QRBP MRAC_PID biplane yaw-filter derivative | QRBP MRAC_PID is absent from the inspected 8fabec3 base. Preserve the older finding for any reintroduction/other branch; no derivative-mapping repair is claimed for that absent implementation. | — |
| FS-003 | Historical; affected implementation absent | QRBP MRAC_PID packed-state size | QRBP MRAC_PID is absent from this base, so the 212-versus-208 defect was not repaired here. Current twelve paths pass exact packing checks; shared copy helpers now reject oversized blocks instead of truncating or overreading. | FS-006 |
| FS-004 | Partial | Geometric rotational feedforward and matching | The new direct geometric mode has a reported full-SPD-inertia matching derivation and implementation. Check retained legacy selection separately; legacy matching defects remain reported. Do not reapply the old expression diagnosis indiscriminately to the new mode. | YAW-05, YAW-13 |
| FS-005 | Implemented; broader validation pending | E-modification leakage sign | Latest audit reports the five geometric rotational fixes, migration of 37 remaining old-helper callers and correction of 13 anti-leakage sites. Verify production builds and controller-family matching/robustness; the sign defect is not still an untouched source task. | YAW-05a, YAW-05d, YAW-14 |
| FS-006 | Implemented and host-tested; target validation pending | Runtime numerical integration | Eleven state-dependent callbacks now unpack RK stages and recompute derivatives without committing working storage. Standalone NMPC correctly has a constant held-error RHS. All 12 implementations pass normal-mode tests (17 direct/legacy cases); predictive lockstep tests, selected UBSan tests and cached-RHS negative control completed. Measure target timing/stack use and complete ROS/PX4/SIL/HIL validation. | YAW-05 robustness; YAW-11 |
| FS-007 | Implemented on current affected path; historical scope retained | Cascaded filter update order | QUADM PID acceleration filters now use current-stage desired-rate outputs; analytic cross-stage forcing regression passes. The older QRBP PID/MRAC_PID cascades are absent from this source base. YAW-04 now seeds the startup cascades consistently. Broader filter-design questions remain under FS-026; target validation remains pending. | YAW-04; FS-026 |
| FS-008 | Implemented; mission/target validation pending | Consistent yaw/control-frame transformation | New audit reports coherent quaternion, position and velocity transforms. Confirm on target and migrate missions to the explicit control-frame contract. | YAW-01, YAW-02, YAW-03, YAW-12 |
| FS-009 | Partial | First-valid-state and stale-state handling | Readiness/freshness/reset checks and shared activation are implemented. Host node-adapter tests cover missing/stale/reset streams, early invalid-sample recovery, configurable waiting periods and startup exceptions. Confirm the full deployed stream/metadata contract and target behavior. | YAW-04, YAW-10, YAW-11 |
| FS-010 | Implemented; target validation pending | Coherent vehicle-state snapshot | Mutex-protected aggregate publication/consumption and concurrent regression are reported implemented. Confirm target concurrency/timing and that consumers use the aggregate path. | YAW-09 |
| FS-011 | Partial | Incoming odometry validation and metadata | Frame conversion, freshness/reset handling and acquisition checks are reported improved. Reconcile the full original finite-value, quaternion, quality, frame and reset contract against delivered implementation; validate rejection/recovery. | YAW-01–04, YAW-09–11 |
| FS-012 | Open | MOCAP packet validation | Validate complete field extraction, delimiters/count, packet length/truncation, finiteness and quaternion validity before publishing a complete sample; define freshness behavior. | — |
| FS-013 | Open | External odometry timing and uncertainty | Resolve zero timestamps and variance semantics, acquisition-clock mapping, VIO confidence/reset handling and loss behavior against the deployed PX4 interface. | — |
| FS-014 | Open | MOCAP angular-rate publication | Resolve the frame and intended use of parsed/logged rates currently published as zero angular velocity. | — |
| FS-015 | Open | VIO mounting and lever arm | Specify/calibrate the camera-to-body pose and velocity point; validate the complete pose/twist transformation, including lever-arm terms where needed. | — |
| FS-016 | Open | VIO acceleration fields | Correct angular-acceleration working/log fields that contain angular velocity; document/version changed log semantics. | — |
| FS-017 | Partial | Attitude-command degeneracies | Euler force-to-attitude construction and zero-force/underdetermined-pitch fallbacks are reported corrected in four sources. Review remaining geometric/predictive zero-force and heading-collinearity cases, Euler singularities, continuity and exception handling. No actuator-limit enforcement is requested. | YAW-07 |
| FS-018 | Partial | PX4 mode/arm acceptance | Continuous prearm publication and activation/fault handling are reported implemented. Verify acceptance acknowledgement/status handling, retries/timeouts, takeover and offboard-loss response; publication alone does not establish acceptance. | YAW-10, YAW-11 |
| FS-019 | Open | PUBLISH_ACTUATOR flag semantics | The flag substitutes zero values while mode/arm/disarm, heartbeat and motor publications continue. Clarify/rename behavior or provide an explicit publication/arming inhibit if that is the intended interface. This is mode semantics, not thrust-percentage enforcement. | — |
| FS-020 | Partial; scope narrowed | Final actuator command numerical validity | Retain finite-value checks, invalid-output behavior and verification of force-to-command conversion/calibration semantics. Remove new thrust-margin limits, saturation compensation, allocation-residual redistribution and achievable-wrench enforcement from the requested backlog. | YAW-11 |
| FS-021 | Partial | Lockstep input and retry contract | YAW-04 adds a controller-level finite-state/nonzero-quaternion/time-reversal guard and catches controller exceptions. Complete validation of reference data, sequences, time/step progression, cache-versus-Step consistency and failed-step semantics before callback/global-cache mutation. | — |
| FS-022 | Open | Predictive trajectory queries mutate history | Make reference evaluation pure in query time or isolate preview state so future queries cannot alter current hover/landing references. | — |
| FS-023 | Open | Trajectory endpoints and landing continuity | Evaluate exact terminal values and generate landing from the selected terminal state, instead of holding the prior sample or assuming a fixed one-metre starting altitude. | — |
| FS-024 | Partial | Configuration and trajectory numerical schemas | Enforce shapes, finiteness, applicable positivity/definiteness/stability, waypoint ordering and polynomial continuity. The new direct-MRAC inertia/gain consistency gate covers only part of this general finding. No thrust-percentage schema or enforcement. | YAW-05 |
| FS-025 | Open; integration prerequisite corrected | Sample period, filters and predictive timing | FS-006 corrects stage evaluation; old forward-Euler filter stability boundaries must not be reused for the corrected RK implementation. Configured-versus-measured time, overrun policy, admissible step ranges and multi-interval warm-start shifts remain open. Invalid nonfinite/nonpositive steps now fail before run-side mutations. | FS-006; YAW-11 |
| FS-026 | Partial | Command-filter scale and consistency | Confirm the reported 0.15 derivative scale and raw-versus-filtered force/attitude derivative relationships. YAW-04 supplies consistent startup equilibrium and reference-state seeding on all twelve current paths, with a one-instance-per-mission policy. Filter design/dynamic consistency remains open; no general in-place controller reset is introduced. | YAW-04, YAW-05 |
| FS-027 | Open; scope narrowed | Disturbance-estimator internal state and reset | Review the mismatch between a bounded estimator output and its continuing internal integral; specify estimator/reset semantics. Do not add actuator-saturation feedback or actuator anti-windup as a requirement. | — |
| FS-028 | Open | Discrete adaptive parameter bounds | Establish a sampled bound or a justified discrete update/projection. Continuous-time derivative projection alone does not certify finite-step parameter containment. Parameter bounds are distinct from actuator limits. | YAW-05 |
| FS-029 | Open | Predictive solver status and deadlines | Add/check factorization and finite-value status, convergence/acceptance, measured deadline handling and a defined numerical fallback/recovery policy. | — |
| FS-030 | Conditional review; actuator-limit redesign excluded | Retained hybrid plan consistency | Original finding concerns a retained torque sequence violating the optimizer's existing thrust-dependent constraints. No new actuator constraints or saturation handling are requested. If the existing constrained optimizer is retained, reconcile its warm-start behavior with its own declared formulation; otherwise retire this finding with that formulation. No source changes were made here. | — |
| FS-031 | Excluded from requested control-design backlog | Adaptive correction outside nominal actuator constraints | Original request for adaptive-authority allocation, saturation feedback and final actuator-constraint enforcement is outside the user-defined unsaturated design scope. Preserve history without calling it a repaired defect. General hybrid matching/interconnection analysis remains under FS-032/033 and YAW-05d. | YAW-05d |
| FS-032 | Partial | Uncertainty representation and adaptive matching | New direct mode has reported full-SPD-J matching and does not claim inertia identification. Still review duplicate QRBP regressors, identifiable combinations, force-regressor frames, legacy/hybrid uncertainty representation and other controller-family matching. | YAW-05, YAW-13, YAW-14 |
| FS-033 | Partial | Implementation-specific guarantees and platform evidence | Retain theorem hypotheses, sampled implementation/outer-inner coupling analysis and build/SIL/HIL/flight evidence. The new joint direct-MRAC proof is conditional; large-error recovery remains open. Analyze under unsaturated actuation, without adding actuator-limit requirements. | YAW-05, YAW-06, YAW-11, YAW-13 |
| FS-034 | Open | Replay logs and run provenance | Capture required filter/integration state, acquisition/step identity, actually published commands, full trajectory/cache, revision/flags/constants and complete callback timing; define precision and schema. | YAW-11 |
| FS-035 | Open | Log units and frame labels | Correct/version inaccurate units and frame labels while preserving an interpretation map for historical logs. | — |
| FS-036 | Open | Lockstep executable identity and launcher | Verify compiled mode/revision/controller identity at runtime rather than only source macros; align privilege comments with actual launcher behavior. | YAW-11 |
| FS-037 | Open | Sine-command test overwrites measurement | Separate desired-command injection from measured attitude, or isolate measurement substitution as an explicitly named test mode. | — |
| FS-038 | Open | MRAC_OBSERVER capability gap | Either implement, initialize, advance and consume an adaptive observer with validation, or consistently mark/rename the existing declarations as scaffolding. | — |
| FS-039 | Historical; affected implementation absent | Adaptation-disabled MRAC_PID default gains | The historical QRBP MRAC_PID selection and its gain file are absent from the inspected source base. Preserve this finding for reintroduction/other branches; do not transfer the zero-Gamma conclusion to other present controllers without checking their gain files. | — |
| FS-040 | Resolved in delivered documentation | Central wiki navigation | Preserve corrected architecture/foundations navigation and separate audit delivery. Remote publication is not established by this consolidation. | — |
| FS-041 | Resolved in delivered documentation | Publications page placeholder | Visible references and bibliography were delivered. Remote publication is not established here. | — |
| FS-042 | Resolved in delivered documentation | Software citation revision/date | Pinned source citation and broader project description were delivered. Remote publication is not established here. | — |
| FS-043 | Open | README tail-sitter paper citation | Apply/verify the supplied citation correction to AIAA SCITECH 2022 Forum, 2022, preserving title/authors/DOI. Earlier audit reports proposal only. | — |

## Complete yaw register

| ID | Status | Issue | Remaining action / disposition | Cross-reference |
|---|---|---|---|---|
| YAW-01 | Implemented; target validation pending | Correct body-to-world quaternion transformation | Validate heading/tilt behavior on target; do not reopen the reported left-multiplication fix. | FS-008/011 |
| YAW-02 | Implemented; mission confirmation pending | Position/velocity and mission-frame consistency | Confirm existing mission coordinates and BODY_FRD/world velocity handling; body rates remain physical. | FS-008/011; YAW-12 |
| YAW-03 | Implemented; target validation pending | Euler state and acquisition measurements | Validate Euler extraction from the corrected quaternion and retention of actual rates/velocities during acquisition. | FS-008/009/011 |
| YAW-04 | Implemented and host-tested; target validation pending | Controller activation state | All 12 current paths have defined runtime storage, measured-state reference initialization, consistent initial command-filter states, and a one-instance-per-mission fault policy. Preflight acquisition and configurable arm/start times are preserved. Complete production ROS/PX4 build, target timing and physical startup-transient validation. See the accompanying YAW-04 validation record. | FS-007/009/026; YAW-11 |
| YAW-05 | Partial; saturation subtask excluded | Direct diagonal-reference MRAC | Complete declared inertia uncertainty and matched-moment/gain admissibility bounds, sampled/filter/aerodynamic robustness and outer-loop coupling. Check retained legacy mode. No online inertia identification or actuator-limit design is requested. | FS-004/005/024/028/032/033 |
| YAW-06 | Open design task | Large-attitude-error recovery | Define the recovery domain and justify a strategy for undesired half-turn equilibria; establish switching/hysteresis/noise/reference/adaptive-state behavior and test exact/near half turns, combined rotations and yaw wrap crossings. Do not add saturation handling or thrust limits. | FS-033 |
| YAW-07 | Partial | Euler-family force/attitude and dynamics | Force-to-attitude construction corrected; finite-angle QUADM PID torque inversion, Euler singularities and remaining direction degeneracies require review. | FS-017 |
| YAW-08 | Implemented on current four paths; target validation pending | Quaternion constructor mapping | Actual-update regressions pass for all four current affected implementations. The historical QRBP PID/MRAC_PID paths are absent from the inspected base; no repair or conversion test is claimed for them. | FS-001 |
| YAW-09 | Implemented; target validation pending | Aggregate state publication | Validate the mutex-protected snapshot on target; concurrent regression already reported. | FS-010 |
| YAW-10 | Implemented activation changes; protocol/target validation pending | PX4 activation and fault behavior | Confirm mode/arm acceptance, takeover, retry/timeout and offboard-loss behavior through the deployed normal path. | FS-009/018 |
| YAW-11 | Open validation | Production and target integration | Full ROS/PX4 builds, target timing/logging, replay, correct compiled selection, bench, normal-path SIL/HIL and controlled-flight evidence remain outstanding. Remove saturation-stress success as a mandated closure gate. | FS-025/033/034/036 |
| YAW-12 | Implemented contract; migration pending | Trajectory coordinate contract | Check missions against startup-heading versus world mode; current trajectory_frame accepts control only. Absolute waypoints/external world vectors are not implicitly converted. | FS-008; YAW-02 |
| YAW-13 | Implemented; target validation under YAW-11 | Weighted geometric attitude gradient | Reported corrected gradient in all five geometric MRAC implementations, finite-difference checks and joint direct-MRAC proof. Preserve proof conditions; no new gradient correction is currently identified. | FS-004/032/033 |
| YAW-14 | Open design task | BACKSTEPPING_GEOMETRIC feedforward/matching | Derive virtual-control derivative, frames, cancellation and adaptive matching. The leakage correction does not close this independent derivation. | FS-005/032/033 |

## YAW-05 subtask reconciliation

| Subtask | Consolidated disposition |
|---|---|
| YAW-05a: rotational leakage sign | Reported implemented in all five geometric rotational loops; covered by FS-005. |
| YAW-05b: Section 6 diagnosis | Diagnosis completed; it does not close retained legacy matching/projection defects. |
| YAW-05c: independent direct adaptation | Reported implemented with independent Kx, Kr and Theta; full-SPD-J matching and joint proof are conditional, not a physical-parameter identification claim. |
| YAW-05c: diagonal reference and offline consistency | Reported implemented, including ordered Kx0 = -D J0 and checks for inertia/damping/gain admissibility. |
| YAW-05c: actual configuration | Open: provide justified inertia entrywise uncertainty/absolute tolerances and additional matched-moment bounds; evaluate the existing consistency contract. Values remain unset in delivered flight files. |
| YAW-05c: saturation regression/redesign | Excluded from the requested backlog by the user's instruction; retain the historical failed test without a pass or closure claim. |
| YAW-05c: robustness/coupling | Open: assess sampling, filters, aerodynamic residuals, declared gain envelope and outer-loop coupling under the agreed unsaturated model. |
| YAW-05d: remaining leakage callers | Reported source correction complete (37 old-helper callers migrated; 13 anti-leakage sites fixed). |
| YAW-05d: broader controller validation | Open: full matching/robustness and production-build evidence for affected families, particularly geometric backstepping and NMPC_HYBRID. |

## Key reconciliation decisions

- **FS-001 / YAW-08:** source inventory now reconciles the older six-path list: four current paths pass actual-update regressions; QRBP PID/MRAC_PID are absent from this base. Historical findings remain traceable without claiming repairs to absent code.
- **FS-004 / YAW-05/13:** the new direct mode supersedes the old geometric feedforward diagnosis in its covered paths; retained legacy behavior still needs a separate disposition.
- **FS-005 / YAW-05a/05d:** do not list leakage-sign repair as untouched work; separate reported repair from remaining controller-family proof/build work.
- **FS-008/010 / YAW-01/02/03/09/12:** frame and snapshot corrections are implemented according to the newer report; mission migration and target checks remain.
- **FS-009/011/018 / YAW-04/10/11:** acquisition and activation improvements do not by themselves close every metadata-validation or PX4 acceptance requirement.
- **FS-017 / YAW-07:** force-to-attitude fixes do not close finite-angle torque inversion, Euler singularities or all geometric/predictive command degeneracies.
- **FS-033 / YAW-06/13:** correcting the weighted gradient and establishing a conditional direct-MRAC proof does not remove the smooth law's undesired half-turn equilibria.
- **FS-040–042:** retain the reported delivered-documentation closures. Publication is not verified in this work.
- **Saturation scope:** YAW-05 saturation treatment and the actuator-enforcement portion of FS-020/027/030/031 are excluded or narrowed as stated; numerical correctness and model consistency remain.

## Sources

1. [Updated_Audit_and_TODO_Diagonal_MRAC.md — supplied attachment](https://chatgpt.com/library?file_id=libfile_fde3_f-5828cd42d3a4819187171c576f50f164_aa3cfaf05c208191a1557e637a08d06f&account_id=personal), read from the supplied workspace copy. Dated December 8, 2026.
2. [Flight_Stack_Audit_Through_Batch_7.md](https://chatgpt.com/library?file_id=libfile_fde3_f-e4a91e4d07508191b6034e1a1e81334b_aa3cfaf05c208191a1557e637a08d06f&account_id=personal), saved version 2, audit revision 6. Dated December 5, 2026.
3. FS-006 source inventory and validation: `Flight_Stack_FS006_Integration.zip` (accompanying delivery); source base and boundaries described above.
4. YAW-04 source correction, [validation record](Validation.md), and [change inventory](Change-Inventory.md) in this repository.
5. User instructions in this conversation: no controller saturation limits, no enforced thrust percentage; users manage saturation avoidance; preserve intentional preflight settling, configurable arming/control-start times, and traceable GitHub changes.

The source audits are preserved. This consolidated register supersedes their combined work-status summary only within the evidence and scope above.
