# Flight Stack — YAW-04 controller initialization

Implemented and host-tested; production/target/SIL/HIL/flight validation remains
pending. Preserve the intentional early measurement settling period. Arming
and control-start times remain user variables with their current 5/10 s defaults.

## Review entry points

- `this_batch_files/docs/Yaw-04-Controller-Initialization.md`: behavior and initial conditions.
- `Change-Inventory.md`: every changed path and its purpose.
- `Validation.md` and `validation_logs/`: scope, commands, counts and raw results.
- `Flight_Stack_Consolidated_Issue_Register_2026-12-08.md`: all 43 FS and 14 YAW records.
- `PROVENANCE.json`: before/after SHA-256 hashes, baselines and final tree/commit.
- `SHA256SUMS.txt`: every delivered package file except the checksum manifest itself.

## Git traceability

Issue-tagged delivery commit: `ed0c3cc2a276a49de5be16a1cc067adc3e62edbf`.
Prior local delivery checkpoint: `bf4f529a7ba2374c07ba2af94564676c099db2e1`.
Original upstream source: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.

The delivery contains **51 YAW-04 changed paths** and
**104 cumulative changed paths**. The local checkpoint represents
previously delivered patches; it is not claimed to exist on GitHub. No remote
branch was modified or pushed.

### If the previous FS-006 delivery is already applied

From a clean review branch in your repository, point `PACKAGE` below to this
extracted package. Check the patch first, then use **one** application method.
Git accepts forward slashes in these paths on Windows as well.

```text
git switch -c audit/yaw-04
git apply --check PACKAGE/patches/yaw04.patch
git am PACKAGE/patches/0001-YAW-04-controller-initialization.patch
git show --stat
git diff --check HEAD~1 HEAD
```

`git am` records the issue-tagged commit message and patch attribution. Its
commit hash may differ locally because the parent/committer metadata may differ.
If you prefer to make your own commit, use `git apply` on `yaw04.patch` instead
of `git am`, review the diff, stage the inventory-listed paths, and commit with
the YAW-04 issue ID. Do not apply both forms.

### If starting from the original upstream baseline

To retain a separate YAW-04 commit, first check/apply
`patches/prerequisite_through_fs006.patch` and commit those earlier audit changes
separately. Then use the YAW-04 procedure above. The prerequisite contains the
previous cumulative work, not newly authored YAW-04 corrections.

Alternatively, `patches/combined_through_yaw04.patch` applies the entire
cumulative correction directly to the recorded original upstream tree. Use
`git apply --check` before applying it. This alternative combines older audit
changes with YAW-04, so the separate-commit route is easier to review.

If a patch check fails, compare your tree with `PROVENANCE.json` and resolve
against the recorded baseline. Do not force an overlay or discard local work.
`this_batch_files/` and `edited_files/` are reference copies, not additional
patches to apply after the Git patch.

The source audit records belong in the main flight-stack repository under
`docs/audits/YAW-04/`, where subsequent commits can update their status. After
review and the applicable build checks, push your review branch through your
usual GitHub workflow.

## Limits

No flight gains, saturation limits, thrust percentages, timing values, or build
selections changed. Initial reference and filter consistency does not erase
real tracking error or establish closed-loop flight readiness. The independent
FS-026 filter-design and YAW-14 backstepping derivation tasks remain open.

## Patch verification

- PASS incremental: clean application, 51 delivered paths byte-identical
- PASS cumulative: clean application, 104 delivered paths byte-identical
- PASS git_am: clean application, 51 delivered paths byte-identical; complete Git tree identical
