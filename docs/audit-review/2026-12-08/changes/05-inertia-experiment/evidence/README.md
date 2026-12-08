# Experimental attitude-aware rotational design

Scope: `andrealaffly/ACSL-flightstack-winged`. No GitHub push or remote edit.
This package retains all previous local corrections and adds a selectable
experimental rotational design across the five geometric controllers.

Read `Attitude_Reference_Design.md`, `Validation_Attitude_Reference.md` and
`Updated_Audit_and_TODO_Attitude_Reference.md` first. The new design has a joint
rotational Lyapunov argument under explicit assumptions and six physical inertia
parameters. It is a replacement parameterization, not a proof of the original
Section 6 Kx/Kr/Theta scheme. The source manuscript was not edited.

## Apply exactly one patch route

- On the exact preceding `Flight_Stack_MRAC_Section6_Corrections.zip` source state,
  use `attitude_reference_incremental.patch`.
- On audited commit `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`, use
  `combined_through_attitude_reference.patch`.

Run `git apply --check /path/to/selected.patch` before `git apply`.
Do not apply both patches. Reconcile other local work before applying these files.
Neither route commits nor pushes anything.

`this_batch_files/` contains only this revision's changed/new files.
`edited_files/` contains the cumulative replacement-file set, preserving repository
paths. `changed_files.json` gives exact inventories and baselines.

## Select the new design for validation

The five gains JSON files contain explicit `ATTITUDE_REFERENCE_INERTIA` settings.
Their checked-in `rotational_design` remains `legacy`. To select the new design
in a suitable validation build, set that field in the selected controller's file
to `attitude_reference_inertia_v1`. This is a startup selection; hot switching is
not supported. The normal-flight platform/controller and build selection must
also be set correctly; this package does not alter the existing QUADM/NMPC and
SIMULATION_LOCKSTEP selections. The runner selects normal mode only in temporary
test headers and enables the new design only within the test process.

The supplied new gains are untuned seeds. Verify the inertia envelope and
actuator-feasible gains before promotion; production builds, coupled SIL/HIL,
logger runtime, fault response and flight checks remain pending. The new mode
retains outer loops, derivative filters and motor allocation, whose limitations
are not removed by the rotational proof. The NA_EBCI rotational extra torque is
excluded from the new mode. YAW-06's exact-half-turn equilibrium remains.

## Evidence included

- Normal and ASan/UBSan actual-source logs; final mathematical regression reruns.
- Nine rotational simulation scenarios, normal and sanitized CSV outputs.
- Negative-control script/log rejecting deletion of either attitude term.
- Configuration inventory and static logger-field checks.
- Patch application/byte comparisons and a SHA-256 manifest.

The four retained Euler-controller tests are regression coverage; this revision
does not change their laws. The broader legacy e-modification caller cleanup
remains a separate pending task. The common-frame suite was not rerun because
its source was unchanged.
