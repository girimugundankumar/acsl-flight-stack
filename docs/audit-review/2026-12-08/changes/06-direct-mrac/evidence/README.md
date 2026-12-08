# Flight Stack — Direct MRAC corrections

For `andrealaffly/ACSL-flightstack-winged`, base `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.
No GitHub pushes. This supersedes `Flight_Stack_Attitude_Reference_Experimental.zip`.

Read `Direct_MRAC_Design.md`, `Validation_Direct_MRAC.md`, and
`Updated_Audit_and_TODO_Direct_MRAC.md` before applying to a target build.
The design adapts independent controller gains, not physical inertia estimates.

## Contents

- `edited_files/`: complete cumulative edited/new files, preserving repository paths.
- `this_batch_files/`: added/modified files relative to the preceding experiment.
- `deleted_files.txt`: the obsolete physical-inertia helper to remove when copying files manually.
- `combined_through_direct_mrac.patch`: cumulative patch from the base commit.
- `direct_mrac_incremental.patch`: patch only from the exact previous experiment package.
- `changed_files.json` and `Change_Inventory_Direct_MRAC.md`: exact path inventories.
- Test logs, simulation CSVs, caller inventory, negative-control script and SHA-256 manifest.

Choose one patch route. For a clean checkout of the base commit:

```bash
git apply --check /path/to/combined_through_direct_mrac.patch
git apply /path/to/combined_through_direct_mrac.patch
```

For a checkout containing the exact previous experimental package instead:

```bash
git apply --check /path/to/direct_mrac_incremental.patch
git apply /path/to/direct_mrac_incremental.patch
```

Do not apply both. If the check fails, reconcile local changes before applying.
Both routes were verified against fresh base trees, including deletion of the
obsolete helper and byte equality of all cumulative files. Applying a patch does
not commit or push. Dependency submodules and production ROS/PX4/Boost dependencies
are not bundled. Standalone test commands are in the validation report.

All five delivered geometric gain files select `direct_mrac_v1`; the global
QUADM/NMPC lockstep build selection is unchanged. Missing mode in older gain files
defaults to legacy. Explicit legacy mode retains the documented structural gaps.
New gains are untuned seeds, not flight-validated settings. YAW-06 remains open.
