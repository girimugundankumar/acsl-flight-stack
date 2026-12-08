# Validation and provenance of this handoff

## Completed for this handoff

- Read destination dev at `807b4ec36055b924f6d6a0d0d360721eb1dd2269`; no remote write or push.
- Recovered the initial audit and nine successive exact change packages.
- Replayed all nine incremental source patches in order; every `git apply --check` passed.
- Reconstructed source tree equals delivery `ed0c3cc2a276a49de5be16a1cc067adc3e62edbf` **as a complete Git tree**, not only selected file bytes.
- Classified all 104 final changed/new paths against destination dev, including explicit ROSTESTDRONE PID candidates.
- Preserved all 43 FS and 14 YAW top-level records, with separate destination applicability.
- Handoff changes are restricted to `docs/audit-review/2026-12-08/`; destination runtime, build configuration, gains, submodules and other files remain identical to pinned dev.

Source package hashes, patch hashes, reconstructed tree/commit identities and
per-file source/destination hashes are recorded under [provenance](provenance/).
These checks establish traceability, not correctness of a future port.

## Prior source validation retained

The final source YAW-04 delivery reports 17 startup cases and 17 integration
cases across 12 implementations (including five legacy repeats), seven selected
lockstep startup cases, three UBSan startup cases, nine prior actual-controller
yaw regressions, frame/node/configuration tests and a deliberately failing
startup negative control. Its detailed counts and limitations are in
[the preserved validation record](reference-final/docs/audits/YAW-04/Validation.md).
Earlier reports/logs accompany each stage and retain historical failures.

Those tests were not rerun for this documentation-only handoff because the
reconstructed reference code is byte-identical and no destination code was
ported. The destination has seven different controller implementations; the
12-controller pass claim must not be transferred to it. No destination ROS/PX4
build, runtime test, target timing, SIL/HIL or flight validation is claimed.

The package-level handoff verification log records clean application of the
**review-documentation** commit series to pinned dev and exact resulting-tree
comparison. Applying the review commits does not implement the proposals.

## Continued destination audit: FS-003

[Stage 10](changes/10-fs003-packing/README.md) adds destination-specific
analysis and a correction tested in an isolated checkout. Its
[validation record](changes/10-fs003-packing/Validation.md) and logs identify
the baseline failure, candidate results, dependencies and limitations. These
are host tests of a proposed dimension correction, not a complete target
production build or SIL/HIL/flight validation. Active destination files remain
identical to `807b4ec` outside this review directory.

An authorized publication attempt could not authenticate and made no remote
change. Andrea then chose to perform all pushes himself, with assistance.
The supplied review bundle is prepared for that manual publication to `dev`.

## Stage 11: FS-002 destination proposal

The follow-up to PR #5 head `306b879` confirms the target biplane yaw-filter
mapping defect. The unmodified target fails 60 of 254 focused checks; the
FS-002 proposal passes all 254. The combined FS-003/FS-002 candidate passes
254 checks with UBSan and the separate 1,045-check FS-003 regression.
Both patch application orders produce identical candidate files.

See [stage-11 validation](changes/11-fs002-yaw-filter/Validation.md) and
[provenance](changes/11-fs002-yaw-filter/provenance.json). These are isolated
host tests of proposed source changes. The review branch modifies only this
review directory; active source and historical evidence are preserved.

## Stage 13 FS-038 observer review

The [FS-038 validation record](changes/13-fs038-observer/Validation.md) documents four paired host scenarios on destination `807b4ec` and their repetition with the proposed documentation edits. The fixture exercised the production controller and logger. It verified independent observer dynamics and measured-state command dependence across consecutive samples.
