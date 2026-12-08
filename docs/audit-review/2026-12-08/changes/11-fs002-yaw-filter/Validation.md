# FS-002 validation — December 8, 2026

Actual QRBP MRAC_PID source at destination `807b4ec` was tested in isolated
checkouts. The review delivery itself changes no active controller source.

| Configuration | Test | Result | Evidence |
| --- | --- | --- | --- |
| Unmodified pinned dev | FS-002 focused test | Expected rejection: 60 failures / 254 checks; exit 1 | [baseline.log](evidence/baseline.log) |
| FS-002 proposal on pinned dev | Same FS-002 test | PASS: 254 checks; exit 0 | [candidate.log](evidence/candidate.log) |
| FS-003 + FS-002 proposals | FS-002 with UBSan | PASS: 254 checks; exit 0; no sanitizer diagnostics | [combined-ubsan.log](evidence/combined-ubsan.log) |
| FS-003 + FS-002 proposals | Existing FS-003 packing regression | PASS: 1,045 checks, 208 active/declared entries, no unwritten entries; exit 0 | [combined-packing.log](evidence/combined-packing.log) |
| Both application orders | Patch/content checks | PASS: identical resulting files; preserved audit IDs | [patch-verification.log](evidence/patch-verification.log) |

## Coverage

The runner compiles the entire actual `MRAC_PID.cpp`, real controller/member
headers, real trajectory implementation, Lyapunov solver and Boost stepper.
Only private access in a temporary header and logging are substituted. No
production method body is extracted or reimplemented.

The focused regression checks:

- Explicit `init()` overwrites deliberately poisoned finite values in all eight
  active filter derivatives, the unused q-yaw derivative and both retained
  desired-rate vectors. No uninitialized read is used to reproduce failure.
- Unique two-component sentinels in each of the eight filter blocks verify
  callback packing; a distinct q-yaw sentinel exposes the incorrect source.
  Distinct packed values independently verify the matching unpack order.
- The actual command routine produces the analytic biplane yaw-acceleration
  RHS for both command signs, both mode selections, and zero/nonzero states.
  The frame matrices and force are explicitly supplied to isolate FS-001.
- That computed RHS reaches indices 14–15, advances through all four actual
  Boost RK4 callback invocations, and produces the expected next state and
  acceleration output. The oracle is the exact held-RHS update currently
  implemented, not the continuous filter's exact exponential solution.
- Both output mode selections are checked. The selective reset preserves the
  filter segment. This is not the pitch-triggered switch's full vehicle test.
- A nonzero yaw command starting with zero states propagates through three
  ticks of the existing cascade, exposing the mapping defect without relying
  solely on artificially seeded cached derivatives.

Nonfilter cached derivatives are seeded to finite values to isolate this task.
The FS-002 harness zero-fills each derivative array before `model()` so the
unrelated FS-003 tail does not contaminate the isolated test on raw dev. This
is test instrumentation, not a production repair. The independent FS-003
regression poisons the whole array with NaNs and verifies complete writes on
the combined candidate.

## Reproduction

After reviewing and applying the proposed patches to an isolated development
checkout, initialize its pinned submodules and use:

```sh
python3 src/acsl_flight/test/run_mrac_pid_yaw_filter_test.py
python3 src/acsl_flight/test/run_mrac_pid_yaw_filter_test.py --sanitize
python3 src/acsl_flight/test/run_mrac_pid_packing_test.py
```

The third command requires the stage-10 FS-003 proposal. To test another
checkout, the FS-002 runner accepts `--repo /path/to/checkout`; to reuse pinned
Eigen/JSON from another checkout, supply `--dependency-repo /path/to/dependencies`.
The runner verifies submodule commit IDs. If needed append
`--boost-include /path/containing/boost`.

Executed environment: g++ 14.2.0, C++17, `-O0`, Boost 1.83.0 headers, Eigen
`9df21dc8b4b576a7aa5c0094daa8d7e8b8be60f0`, JSON
`8c391e04fe4195d8be862c97f38cfe10e2a3472e`. UBSan flags:
`-fsanitize=undefined -fno-sanitize-recover=all -fno-omit-frame-pointer`.
Gains are loaded unchanged from pinned destination files. File and patch
hashes are in [provenance.json](provenance.json).

## Limits

No full nonlinear `run()`, ROS/PX4 production build, logging backend, target
execution/timing, SIL/HIL or flight was tested. No memory-sanitizer or complete
initialization claim is made. Tests demonstrate the specific mapping repair
and limited working-state initialization, not closed-loop guarantees.

FS-003 remains a separate proposed dimension repair. FS-006 stage recomputation,
FS-007 cascade order, FS-026 filter scale, and broader YAW-04 activation/reset
work remain open on destination. Giri's implementation and validation commits
are still required before marking FS-002 implemented on dev.
