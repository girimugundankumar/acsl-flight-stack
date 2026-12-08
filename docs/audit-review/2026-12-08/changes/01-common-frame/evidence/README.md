# Common frame and initialization patch

For `andrealaffly/ACSL-flightstack-winged`, based on commit `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`. No GitHub push or remote source modification was performed.

## Contents

- `edited_files/`: all 24 changed/new files, retaining repository-relative paths.
- `common_frame_fix.patch`: the same changes as an applicable Git patch.
- `changed_files.json`: exact file inventory.
- `Validation_Results.md` and two test logs: completed checks and remaining validation.
- `Updated_Yaw_Audit.md`: focused audit update, including unresolved controller issues.
- `SHA256SUMS.txt`: checksums of all other packaged files.

Use either the patch or the edited-file copies, not both. From a clean checkout of the stated base (preserve any local work first):

```bash
git apply --check /path/to/common_frame_fix.patch
git apply /path/to/common_frame_fix.patch
```

These commands only modify the local checkout. No push command is included. If the checkout differs, inspect and reconcile conflicts rather than overwriting other work.

## Change inventory

| Area | Changes |
|---|---|
| Frame conversion | New validated ControlFrame core; shared read_pix adapter; consistent position, velocity, quaternion and Euler output; preserved physical body rates |
| Initialization | Stable one-time capture, frame/reset detection, sample ordering and freshness checks, explicit frame configuration |
| State handoff | Mutex-protected complete snapshots with readiness and reference metadata |
| Activation | New FlightActivation gate, steady mission clock, prearm stream continuity, validated arming/control handoff, latched fault behavior |
| Configuration | Optional OdometryInitialization defaults/parser and updated example JSON |
| Documentation | `docs/Common-Frame-Initialization.md` with equations, settings, trajectory convention, fault policy and deployment limits |
| Tests | Core regression and CMake registration; actual node adapters using test-only ROS/controller stubs; actual JSON reader regression; standalone runner |

The shared normal-flight path covers QUADM, QRBP and X8. Platform-specific control laws/gains and build selections are unchanged. The base selects lockstep and QUADM/NMPC: configure the normal-flight build and intended controller before target validation. This patch does not claim complete flight qualification or correction of the separate MRAC feedforward and PID findings.
