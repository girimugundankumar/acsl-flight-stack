# Flight Stack — FS-006 numerical integration correction

Repository: `andrealaffly/ACSL-flightstack-winged` only. December 8, 2026.
Base: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.

This delivery carries forward the exact diagonal direct-MRAC corrections and
corrects the controller-state integration callbacks. Eleven state-dependent
callbacks now evaluate their supplied Runge–Kutta stage states. Standalone NMPC
has a correctly state-independent held-error integral. The five independent
direct rotational helpers already had stage-dependent RK4 and remain once-per-tick.

Read `Validation_FS006.md`, `Change_Inventory_FS006.md`, and
`Updated_Consolidated_Audit_FS006.md`. The audit marks source/host-test completion
separately from target validation. No GitHub push or flight deployment was performed.

## Contents

- `this_batch_files/`: 34 added/modified repository paths for this correction.
- `edited_files/`: 88 cumulative changed/new repository files through this correction.
- `fs006_incremental.patch`: apply after the exact prior diagonal direct-MRAC delivery.
- `combined_through_fs006.patch`: apply to a clean checkout of the pinned source base.
- `changed_files.json`: this batch's exact paths, sizes and SHA-256 values.
- `Validation_Record.json`, `validation_logs/`: machine-readable evidence and host logs.
- `SHA256SUMS.txt`: checksum manifest for all other package files.

Neither folder is a full repository. Dependencies/submodules, binaries and private
workspace Git metadata are not bundled. The separate audit/report files at package
root are review deliverables, not extra source-repository upload files.

## Apply exactly one route

For a checkout containing the exact prior `Flight_Stack_Diagonal_Direct_MRAC.zip`
changes, from the repository root:

```bash
git apply --check /path/to/package/fs006_incremental.patch
git apply /path/to/package/fs006_incremental.patch
```

For a clean checkout of `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`:

```bash
git apply --check /path/to/package/combined_through_fs006.patch
git apply /path/to/package/combined_through_fs006.patch
```

Do not apply both. If the check fails, reconcile the local revision/changes before
applying. Both routes were tested on independent clean trees and reproduce every
corresponding delivered file byte-for-byte. Applying a patch does not commit or push.

## Validation boundaries

Actual controller code passed host integration tests across all 12 implementations,
with both rotational modes on five geometric controllers. The earlier nine yaw
regression cases passed. Predictive lockstep-path and selected sanitizer tests
also passed. The injected cached-RHS defect is correctly rejected.

ROS/PX4 production builds, target timing/stack use, normal-path SIL/HIL and flight
remain untested. Recomputing stages increases computation; do not infer target
deadline performance from numerical convergence tests. The held-input numerical
contract is documented in `edited_files/docs/Numerical-Integration.md`.

Control design assumes unsaturated actuation. Users manage saturation avoidance;
no thrust-percentage enforcement or new actuator limits/compensation were added.
Existing flight gains, global controller selection and actuator-allocation code
were not changed. Inertia-uncertainty declarations remain a separate model contract.
