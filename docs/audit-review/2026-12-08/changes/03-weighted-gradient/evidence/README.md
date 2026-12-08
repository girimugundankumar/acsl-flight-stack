# Flight stack — YAW-13 correction and updated to-do list

Repository: `andrealaffly/ACSL-flightstack-winged`  
Original audited commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
No GitHub push, remote edit or PR was performed.

## Result and scope

The weighted attitude error is now expressed in body coordinates in all five
geometric MRAC implementations: QUADM standard/2L/NA_EBCI, QRBP and X8.
Single-axis normalization, gains, reference models, adaptive update laws and
allocation are unchanged in this revision. YAW-06 is explicitly on the active
to-do list as future large-error design work; no hybrid law is introduced here.

- `Derivation_YAW13.md`: frame derivation, exact energy identity with reference
  lag, and an ideal nominal invariant-region/convergence argument.
- `Validation_YAW13.md`: 24,663 checks passed in each normal and sanitized run;
  scope, substitutions, commands and remaining validation.
- `Updated_Audit_and_TODO_YAW13.md`: all focused audit items and active work list.
- `Control-Correction-TODO.md`: standalone copy of the source to-do document.
- `edited_files/`: 45 cumulative changed/new files, preserving repository paths.
- `changed_files.json`: 16 files changed/added in this revision and all 45
  cumulative files.
- Two alternative patches, logs, gain-condition evidence, negative-control script
  and SHA-256 checksums.

## Apply exactly one patch

If the preceding **YAW-05–08 package** is already applied:

```bash
git apply --check /path/to/yaw13_incremental.patch
git apply /path/to/yaw13_incremental.patch
```

If starting from the **original audited commit**:

```bash
git apply --check /path/to/combined_through_yaw13.patch
git apply /path/to/combined_through_yaw13.patch
```

Do not apply both alternatives. If only the first common-frame package has been
applied, also apply its YAW-05–08 successor before the incremental YAW-13 patch,
or use a clean checkout of the original audited commit with the cumulative patch.
Preserve local work and reconcile conflicts on other revisions. No push command
is included.

Both routes were checked by actual application and byte comparison of all 45
files. Full adaptive proof reconciliation and ROS/PX4/SIL/HIL/flight qualification
remain outstanding. The repository's lockstep/controller selections are unchanged.
