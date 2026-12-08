# Complete change history since the initial yaw audit

The nine original incremental patches were replayed sequentially from the
recorded audit base. The reconstructed final **entire Git tree** matches source
delivery `ed0c3cc` exactly. Reconstruction commit hashes are new provenance
checkpoints, not original historical commits or destination implementations.

| Stage | Change / audit IDs | Current disposition | Destination review commit |
| --- | --- | --- | --- |
| [01-common-frame](changes/01-common-frame/README.md) | Unify acquisition frames, snapshots and activation; YAW-01/02/03/09/10/12 | Retained foundation; adapt normal-node wiring. | `acedd253a2f8` |
| [02-yaw-05-08](changes/02-yaw-05-08/README.md) | Correct force-to-attitude, quaternion and nominal rotational conventions; YAW-05/07/08 | Euler fixes retained; later stages supersede parts of geometric rotation. | `5037127bddea` |
| [03-weighted-gradient](changes/03-weighted-gradient/README.md) | Correct body-coordinate weighted attitude gradient; YAW-13 | Retained in final geometric reference; corresponding target controllers are absent. | `8e6eea668ef0` |
| [04-section6-leakage](changes/04-section6-leakage/README.md) | Separate adaptive gradient and leakage signs; audit Section 6 matching; YAW-05a/05b; FS-005 | Sign correction retained; matching diagnosis remains relevant to legacy laws. | `cc7d84fcab68` |
| [05-inertia-experiment](changes/05-inertia-experiment/README.md) | Archive attitude-aware physical-inertia experiment; YAW-05c (superseded experiment) | SUPERSEDED: do not implement this physical-inertia parameterization; stage 06 replaces it. | `8172aa7e26de` |
| [06-direct-mrac](changes/06-direct-mrac/README.md) | Use independent direct-MRAC gains and migrate leakage callers; YAW-05c/05d; FS-004/005/032 | Direct controller-gain design retained; scalar reference superseded in stage 07. | `873e437ed897` |
| [07-diagonal-reference](changes/07-diagonal-reference/README.md) | Use diagonal reference and declared inertia consistency checks; YAW-05c; FS-024/028 | Retained final rotational reference; justified uncertainty declarations still required. | `806abd05c4e0` |
| [08-stage-integration](changes/08-stage-integration/README.md) | Recompute RK-stage dynamics and correct PID cascade ordering; FS-006/007 | Retained numerical correction; additional target controllers require their own audit. | `7bb8ba7544a2` |
| [09-yaw04-startup](changes/09-yaw04-startup/README.md) | Initialize controller states while preserving preflight settling; YAW-04; FS-007/009/026 | Latest startup correction; target review must include observer/hybrid reset states. | `73c5aa6f55c0` |
| [10-fs003-packing](changes/10-fs003-packing/README.md) | Audit target QRBP MRAC_PID dimension; FS-003 | Confirmed target defect; 208-entry correction proposed with host regression. Giri implementation pending. | [Stage commit history after publication](https://github.com/girimugundankumar/acsl-flight-stack/commits/dev/docs/audit-review/2026-12-08/changes/10-fs003-packing) |
| [11-fs002-yaw-filter](changes/11-fs002-yaw-filter/README.md) | Audit and test target biplane yaw-acceleration mapping; FS-002 | Destination-specific correction proposed; Giri implementation pending. | See this stage’s Git history after publication |
| [12-fs039-adaptation-profile](changes/12-fs039-adaptation-profile/README.md) | Audit shipped QRBP MRAC_PID gain profile (FS-039) | Adaptation-disabled baseline confirmed in both modes. Baseline label and archived-gain manifest proposed. | See stage history after publication |
| [13-fs038-observer](changes/13-fs038-observer/README.md) | Trace both QRBP adaptive observer estimates to telemetry and test command dependence (FS-038) | Paired host tests confirm measured-state feedback. Controller description proposed. Initial observer gains cross-referenced to FS-028. | See stage history after publication |
| [15-fs026-command-filters](changes/15-fs026-command-filters/README.md) | Characterize command-filter scale, phase, startup and moving-attitude consistency (FS-026) | Confirmed on PR #6 in both backstepping modes. Filter intent and command design remain open. | Independent review of implementation `f9e3fab` |

The original diagnosis is in [00-original-audit](history/00-original-audit/).
Superseded work remains visible for review; do not deploy stage 05 or restore
its deleted inertia helper. Stage 06 supersedes it; stage 07 replaces the scalar
reference. Later FS-006/YAW-04 corrections and the current unsaturated scope
remain part of the final proposal.

Review commit hashes above refer to the supplied dev-based handoff series.
They become GitHub-visible only after that series is published, and may change
if applied with different parent/committer metadata. Audit IDs and stage paths
are the stable identifiers. Record the actual published implementation commits
in the decision tracker.

Stage 10 starts the continued audit of the destination itself. It is not part
of the nine-stage original-source reconstruction or the 104-file historical
reference snapshot. Its patch is scoped to the recorded destination revision.

Stage 11 extends PR #5 head `306b879` with the FS-002 proposal and its own
validation. Historical stage-10 reports are retained as evidence from that
checkpoint; stage 11 is now the current FS-002 proposal.
