# Destination compatibility

Destination: `girimugundankumar/acsl-flight-stack:dev`, inspected at
`807b4ec36055b924f6d6a0d0d360721eb1dd2269`. Original audited source: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee` in
`andrealaffly/ACSL-flightstack-winged`. Final reference: `ed0c3cc2a276a49de5be16a1cc067adc3e62edbf`.

Both fetched histories are non-shallow; `git merge-base` returned no common
ancestor. Direct diff between destination and original audit base touches
120 paths (including different controllers, platform naming, build wiring,
submodule revisions, and observer code). This is not a routine fast-forward or
an automatic cherry-pick of the previous delivery.

## Controller mapping

| Reference implementation | Destination at inspected dev | Review action |
| --- | --- | --- |
| QRBP MRAC_GEOMETRIC | Absent | Design transfer only if Giri chooses to add it; no automatic import |
| QRBP MRAC_OBSERVER | Present, different | [Stage 13](changes/13-fs038-observer/README.md) verifies two integrated observers used for telemetry alongside measured-state feedback. Preserve the 271-entry target layout when reviewing other changes. |
| QRBP MRAC_OMEGA | Present, different | Review current Euler/rate and adaptive paths |
| QRBP PID_OMEGA | Present | Review shared helper and startup changes in target context |
| QUADM PID | Candidate counterpart: ROSTESTDRONE PID | Reconcile names, physical constants, includes, gains, logger and selection |
| QUADM BACKSTEPPING_GEOMETRIC | Absent | Reference design/evidence; YAW-14 derivation remains open |
| QUADM MRAC_GEOMETRIC | Absent | Reference design/evidence, not an existing target correction |
| QUADM MRAC_GEOMETRIC_2L | Absent | Reference design/evidence, not an existing target correction |
| QUADM MRAC_GEOMETRIC_NA_EBCI | Absent | Reference design/evidence, not an existing target correction |
| QUADM NMPC | Absent | Do not assume predictive controller/interface exists |
| QUADM NMPC_HYBRID | Absent | Distinct from target QRBP MRAC_HYBRID |
| X8 MRAC_GEOMETRIC | Absent | No X8 platform import is included |
| Additional target QRBP PID | Present; absent from audited reference base | Include in the target quaternion/filter/startup audit |
| Additional target QRBP MRAC_PID | Present; absent from audited reference base | Revisit FS-002/003/039 and biplane/reset behavior |
| Additional target QRBP MRAC_HYBRID | Present; absent from audited reference base | Audit its reset/packing/adaptive paths separately |

The destination contains seven controller source implementations; the previous
12-controller test claim belongs exclusively to the reference source.

## Material differences that must remain visible

- `MRAC_OBSERVER::run()` advances two translational observers. The first
  update seeds both from measured position and velocity. Their estimates reach
  the logger and the controller takes feedback from vehicle state. The
  [FS-038 host results](changes/13-fs038-observer/Validation.md) establish
  these paths on this destination.
- Target QRBP MRAC_PID declares `NSI 212` and includes separate quad/biplane
  filter blocks. FS-002/003/039 were historical/absent on the reference base;
  they require fresh review on this target. No repair is claimed here.
- The target does not contain the reference lockstep node/interfaces. Its
  exception handling and reference-cache changes are conditional proposals.
- The target uses `rostestdrone` rather than reference `quadm` for the PID path.
  A filename match/rename is not enough to validate constants or flight gains.
- Both current configuration examples already expose `arm_time=5` and
  `start_time=10`. Preserve those configurable variables and intentional early
  settling; do not replace them with hard-coded timing.
- Do not replace target CMake, global/controller selectors, submodule pins,
  aerodynamics, or shared helpers wholesale with the reference versions.

## File classification totals

- AUDITED_PATH_ABSENT_ON_DEV: 35
- DIVERGED_REVIEW_REQUIRED: 15
- NEW_REFERENCE_FILE: 43
- RENAMED_CANDIDATE_REQUIRES_ADAPTATION: 3
- SAME_AS_AUDITED_BASE_REVIEW_REQUIRED: 8

Eight unchanged-base paths can simplify a focused review; they do not make the
entire source patch applicable. The complete path/byte comparisons are in
[File-Map.md](File-Map.md).
