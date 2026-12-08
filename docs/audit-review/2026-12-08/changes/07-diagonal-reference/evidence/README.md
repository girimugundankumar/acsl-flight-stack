# Flight Stack — Diagonal direct-MRAC reference

Repository: `andrealaffly/ACSL-flightstack-winged`; base `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.
No commits, pushes or flight deployment. This supersedes the scalar-reference
`Flight_Stack_Direct_MRAC_Corrections.zip` delivery.

Start with `Diagonal_Reference_Preflight.md`, `Validation_Diagonal_MRAC.md` and
`Updated_Audit_and_TODO_Diagonal_MRAC.md`. `Direct_MRAC_Design.md` contains the
updated joint proof. Direct controller-gain adaptation is retained; no online
physical inertia estimate is formed.

All five flight gain files deliberately leave `entrywise_percent` null. Set the
justified percentage and absolute entrywise tolerances before flight. Unset or
inconsistent declarations fail both the preflight check and controller
initialization. Test percentages exist only in temporary copies. A passed
inertia/reference check does not close the documented torque-clipping failure,
YAW-06 or production/SIL/HIL/flight validation tasks.

## Contents and application

- `edited_files/`: all 75 cumulative edited/new repository files.
- `this_batch_files/`: this revision's 16 added/modified paths.
- `combined_through_diagonal_reference.patch`: cumulative patch from the base.
- `diagonal_reference_incremental.patch`: only from the exact previous direct-MRAC package.
- `changed_files.json`, `Change_Inventory_Diagonal_MRAC.md`: exact inventories.
- Validation logs, preflight reports, simulation CSVs, injected-defect scripts and SHA-256 manifest.

Choose one patch route. For a clean checkout of the base:

```bash
git apply --check /path/to/combined_through_diagonal_reference.patch
git apply /path/to/combined_through_diagonal_reference.patch
```

For a checkout containing the exact previous direct-MRAC package:

```bash
git apply --check /path/to/diagonal_reference_incremental.patch
git apply /path/to/diagonal_reference_incremental.patch
```

Do not apply both. Reconcile unrelated local changes if the check fails. Both
routes were tested against fresh base trees and reproduced every delivered file
byte-for-byte. Applying the patches does not commit or push. The obsolete physical
inertia helper remains absent. This incremental revision has no file deletions.
Dependency submodules and ROS/PX4/Boost dependencies are not bundled.

All five geometric configurations still select direct mode. Global QUADM/NMPC
lockstep build selection is unchanged. Legacy mode retains its documented gaps.
Use the guide's preflight command after configuring the selected aircraft and
repeat checks after nominal inertia, payload, tolerance, gain or feature-scale
changes. The checker compiles current platform constants and prints them.
