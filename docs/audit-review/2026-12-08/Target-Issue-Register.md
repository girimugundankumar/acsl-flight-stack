# Target issue register — all source audit IDs retained

Target: `girimugundankumar/acsl-flight-stack:dev` at `807b4ec`. Reviewer: Giri.
The 43 FS IDs and 14 top-level YAW IDs overlap; this is not a count of 57 unique
open defects. The reference status is historical evidence from the other code
baseline. **No source correction is marked implemented on destination dev by
this review-only handoff.** Add destination implementation/test commit links
when Giri accepts and implements a proposal.

Full original rationale, cross-references and YAW-05 subitems remain in the
[final source register](reference-final/docs/audits/YAW-04/Issue-Register.md).
That file retains its original repository scope intentionally. This table and
[Target-Compatibility.md](Target-Compatibility.md) govern destination status.

| Audit ID | Issue | Reference-source status | Destination disposition | Cross-reference |
| --- | --- | --- | --- | --- |
| FS-001 | Quaternion component assignment | Implemented on current paths; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-08 |
| FS-002 | QRBP MRAC_PID biplane yaw-filter derivative | Historical; affected implementation absent | Confirmed on target. Stage 11 proposes corrected b-yaw derivative mapping and scoped working-state initialization, with actual-controller host regression. Pending Giri review/implementation; active dev source unchanged. | [Stage 11](changes/11-fs002-yaw-filter/README.md); FS-003/006/007 |
| FS-003 | QRBP MRAC_PID packed-state size | Historical; affected implementation absent | Confirmed: 212 declared, 208 active. Destination-specific proposal and host regression in stage 10; pending Giri review and implementation. Active dev code unchanged. | [Stage 10](changes/10-fs003-packing/README.md); FS-006 |
| FS-004 | Geometric rotational feedforward and matching | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-05, YAW-13 |
| FS-005 | E-modification leakage sign | Implemented; broader validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-05a, YAW-05d, YAW-14 |
| FS-006 | Runtime numerical integration | Implemented and host-tested; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-05 robustness; YAW-11 |
| FS-007 | Cascaded filter update order | Implemented on current affected path; historical scope retained | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-04; FS-026 |
| FS-008 | Consistent yaw/control-frame transformation | Implemented; mission/target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-01, YAW-02, YAW-03, YAW-12 |
| FS-009 | First-valid-state and stale-state handling | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-04, YAW-10, YAW-11 |
| FS-010 | Coherent vehicle-state snapshot | Implemented; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-09 |
| FS-011 | Incoming odometry validation and metadata | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-01–04, YAW-09–11 |
| FS-012 | MOCAP packet validation | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-013 | External odometry timing and uncertainty | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-014 | MOCAP angular-rate publication | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-015 | VIO mounting and lever arm | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-016 | VIO acceleration fields | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-017 | Attitude-command degeneracies | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-07 |
| FS-018 | PX4 mode/arm acceptance | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-10, YAW-11 |
| FS-019 | PUBLISH_ACTUATOR flag semantics | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-020 | Final actuator command numerical validity | Partial; scope narrowed | Review numerical/formulation behavior only within the agreed unsaturated scope; no new actuator-limit requirement. | YAW-11 |
| FS-021 | Lockstep input and retry contract | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-022 | Predictive trajectory queries mutate history | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-023 | Trajectory endpoints and landing continuity | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-024 | Configuration and trajectory numerical schemas | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-05 |
| FS-025 | Sample period, filters and predictive timing | Open; integration prerequisite corrected | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-006; YAW-11 |
| FS-026 | Command-filter scale and consistency | Fixed cascades and geometric profiles characterized. Hybrid uses filtered direction and raw magnitude. | Confirmed on PR #6 at `f9e3fab` in both QUADM backstepping modes. Open for command design and target validation. | [Stage 15](changes/15-fs026-command-filters/README.md) · YAW-04/07/14 · FS-007/017 |
| FS-027 | Disturbance-estimator internal state and reset | Open; scope narrowed | Review numerical/formulation behavior only within the agreed unsaturated scope; no new actuator-limit requirement. | — |
| FS-028 | Discrete adaptive parameter bounds | Open | QRBP MRAC_OBSERVER initializes both copies of the output gain and the two-layer transient gain outside their respective configured outer projection balls. Intended initialization and bounds remain open. | YAW-05 · [FS-038 stage 13](changes/13-fs038-observer/README.md) |
| FS-029 | Predictive solver status and deadlines | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-030 | Retained hybrid plan consistency | Conditional review; actuator-limit redesign excluded | Review numerical/formulation behavior only within the agreed unsaturated scope; no new actuator-limit requirement. | — |
| FS-031 | Adaptive correction outside nominal actuator constraints | Excluded from requested control-design backlog | Excluded by user scope; preserve historical rationale without adding saturation handling. | YAW-05d |
| FS-032 | Uncertainty representation and adaptive matching | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-05, YAW-13, YAW-14 |
| FS-033 | Implementation-specific guarantees and platform evidence | Partial | Destination production build, target timing and normal-path SIL/HIL/flight evidence outstanding. | YAW-05, YAW-06, YAW-11, YAW-13 |
| FS-034 | Replay logs and run provenance | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-11 |
| FS-035 | Log units and frame labels | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-036 | Lockstep executable identity and launcher | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | YAW-11 |
| FS-037 | Sine-command test overwrites measurement | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| FS-038 | MRAC_OBSERVER capability gap | Open | QRBP MRAO and two-layer MRAO both initialize, advance and log estimates. Paired host tests confirm measured-state feedback. The documentation proposal and intended role await Giri’s disposition. | [Stage 13](changes/13-fs038-observer/README.md) · FS-006, FS-028, FS-035 |
| FS-039 | Adaptation-disabled MRAC_PID default gains | Historical; affected implementation absent | Confirmed on target. All nine effective Gamma matrices vanish in the shipped profile. Host tests verified zero adaptive corrections in both modes. Baseline label and run-manifest proposal pending Giri review. | [Stage 12](changes/12-fs039-adaptation-profile/README.md) |
| FS-040 | Central wiki navigation | Resolved in delivered documentation | Historical documentation result for the source project; verify relevance/publication separately for this repository. | — |
| FS-041 | Publications page placeholder | Resolved in delivered documentation | Historical documentation result for the source project; verify relevance/publication separately for this repository. | — |
| FS-042 | Software citation revision/date | Resolved in delivered documentation | Historical documentation result for the source project; verify relevance/publication separately for this repository. | — |
| FS-043 | README tail-sitter paper citation | Open | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | — |
| YAW-01 | Correct body-to-world quaternion transformation | Implemented; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-008/011 |
| YAW-02 | Position/velocity and mission-frame consistency | Implemented; mission confirmation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-008/011; YAW-12 |
| YAW-03 | Euler state and acquisition measurements | Implemented; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-008/009/011 |
| YAW-04 | Controller activation state | Implemented and host-tested; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-007/009/026; YAW-11 |
| YAW-05 | Direct diagonal-reference MRAC | Partial; saturation subtask excluded | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-004/005/024/028/032/033 |
| YAW-06 | Large-attitude-error recovery | Open design task | Open design task; not closed by prior patches or this handoff. | FS-033 |
| YAW-07 | Euler-family force/attitude and dynamics | Partial | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-017 |
| YAW-08 | Quaternion constructor mapping | Implemented on current four paths; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-001 |
| YAW-09 | Aggregate state publication | Implemented; target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-010 |
| YAW-10 | PX4 activation and fault behavior | Implemented activation changes; protocol/target validation pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-009/018 |
| YAW-11 | Production and target integration | Open validation | Destination production build, target timing and normal-path SIL/HIL/flight evidence outstanding. | FS-025/033/034/036 |
| YAW-12 | Trajectory coordinate contract | Implemented contract; migration pending | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-008; YAW-02 |
| YAW-13 | Weighted geometric attitude gradient | Implemented; target validation under YAW-11 | Pending destination review/adaptation; reference implementation/tests do not establish target closure. | FS-004/032/033 |
| YAW-14 | BACKSTEPPING_GEOMETRIC feedforward/matching | Open design task | Open design task; not closed by prior patches or this handoff. | FS-005/032/033 |
