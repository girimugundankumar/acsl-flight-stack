# Flight Stack — cumulative frame and YAW-05–08 corrections

Repository: `andrealaffly/ACSL-flightstack-winged`  
Audited base: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
No GitHub push, remote edit or PR was performed.

## Apply one patch

If the previous **common-frame** package is already applied, use:

```bash
git apply --check /path/to/yaw_05_08_incremental.patch
git apply /path/to/yaw_05_08_incremental.patch
```

If starting from the original audited commit, use the cumulative patch:

```bash
git apply --check /path/to/combined_frame_and_yaw.patch
git apply /path/to/combined_frame_and_yaw.patch
```

Do not apply both alternatives. Preserve existing local work and inspect any
conflicts on a different revision. These commands only edit the local checkout.
No push command is included.

`edited_files/` contains all 43 cumulative changed/new files with repository
paths preserved. This revision changes/adds 21 files; `changed_files.json`
identifies both inventories. The previous common-frame changes remain included.

## Outcomes

- YAW-05: corrected nominal rotational feedforward and component-derivative
  convention in five geometric MRAC implementations.
- YAW-06: documented/tested the existing smooth law's undesired half-turn
  equilibria, as requested; no hybrid redesign.
- YAW-07: corrected force-to-desired-attitude construction in four Euler
  controllers, with defined degenerate-force behavior.
- YAW-08: corrected scalar-first quaternion assignment in those four controllers.

Read `Validation_Yaw_05_08.md` for run outcomes and limits and
`Updated_Yaw_Audit_05_08.md` for current audit status. The source document
`edited_files/docs/Yaw-05-08-Corrections.md` gives derivations and exact controller
coverage. `SHA256SUMS.txt` covers every other packaged file.

The audit adds two related open items: weighted attitude-error frame/gradient
consistency and the separate backstepping feedforward expression. Full adaptive
proof reconciliation, complete ROS/PX4 builds, SIL/HIL and flight validation
remain outstanding. Test success is not flight qualification.

Build selections are unchanged: the repository still selects lockstep and
QUADM/NMPC. Select normal flight and the intended platform/controller for target
validation. Confirm trajectory coordinates against the common-frame policy.
