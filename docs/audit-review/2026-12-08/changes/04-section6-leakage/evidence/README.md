# Flight-stack Section 6 / rotational MRAC correction package

Scope: `andrealaffly/ACSL-flightstack-winged` only. No GitHub push performed.
This package follows `Flight_Stack_YAW13_Correction.zip` and retains all its edits.
The supplied QRBP manuscript was used as a reference and was not edited.

## Read first

- `Section6_MRAC_Audit.md`: paper-to-code comparison, corrected leakage law,
  exact matching and projection counterexamples, and recommended design remedy.
- `Validation_Section6.md`: executed tests and their limitations.
- `Updated_Audit_and_TODO_Section6.md`: complete focused YAW-01–14 status table
  and new YAW-05 subfindings. YAW-06 remains on the active to-do list.
- `Control-Correction-TODO.md`: concise current work queue.

## Apply one route

1. If your checkout already contains the exact prior YAW-13 package, use
   `section6_incremental.patch`.
2. If your checkout is the original audited commit
   `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`, use
   `combined_through_section6.patch`.

Run `git apply --check /path/to/the_selected.patch` before `git apply`.
Do not apply both patches. A different checkout needs review/reconciliation;
copying files over unrelated local work is not a substitute for that check.
Neither patch commits nor pushes anything.

`edited_files/` contains the complete cumulative replacement-file set;
`this_batch_files/` contains only this batch's changes. Paths mirror the repository.
`changed_files.json` identifies every file and baseline. SHA256SUMS covers all
package members except itself. Test scripts, logs, a negative-control script,
gain inventory, manuscript reference hash and patch verification are included.

## Implementation boundary

This batch fixes the leakage sign in the five geometric rotational loops using
an explicit signed-update API, adds nonzero-state tests and registers the new
standalone test in CMake. It does not silently change reference models, parameter
bounds, projection geometry, gains or controller selections. Those design changes
must address the specific Section 6 contradictions documented in the audit.
Other old-helper callers remain listed for a subsequent focused coding batch.

Full production builds and target validation remain pending. No general adaptive
stability or flight-readiness claim is made by the standalone regressions.
