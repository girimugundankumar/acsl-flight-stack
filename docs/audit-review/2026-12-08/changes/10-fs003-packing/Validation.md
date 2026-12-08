# FS-003 validation — December 8, 2026

The proposed patch was tested in an isolated checkout of destination base
`807b4ec36055b924f6d6a0d0d360721eb1dd2269`. The review branch's active source
is still unchanged. This is a host regression of one proposed correction.

| Case | Declared / active scalar count | Result | Evidence |
| --- | --- | --- | --- |
| Unmodified destination controller | 212 / 208 | Expected rejection: 12 failures in 1,053 checks; four unwritten derivative entries | [baseline.log](evidence/baseline.log) |
| Proposed dimension correction | 208 / 208 | PASS: 1,045 checks; no unwritten derivative entries | [candidate.log](evidence/candidate.log) |
| Proposed correction with UBSan | 208 / 208 | PASS: 1,045 checks; no reported undefined behavior in exercised paths | [ubsan.log](evidence/ubsan.log) |

The baseline has eight more per-entry checks because its array has four extra
entries in each of the derivative-coverage and RK4-output loops. It fails the
same regression used for the candidate, without a special expected-failure
path inside the C++ test. Exit codes were 1, 0 and 0, respectively.

## What was exercised

- Complete active-layout size, derived from the actual matrix dimensions.
- Actual `model()` overwriting an independent derivative array initially filled
  with NaNs, despite separately zeroing the controller member `dy`.
- Actual `assign_from_rk4()` with distinct scalar values across every active
  vector and matrix, verifying storage order and complete coverage.
- Actual `reset_integrator_states()`, checking both member values and the
  packed array: designated rotational states reset, remaining states preserve
  their exact values, and all array entries belong to the layout.
- Actual Boost RK4 with the production callback, all four evaluations, and a
  seeded constant derivative with a known exact solution. The wrapper poisons
  each derivative output before the callback to expose incomplete writes
  deterministically; no uninitialized storage is intentionally read.

The runner compiles the full actual `MRAC_PID.cpp`, its actual member/helper
headers, actual trajectory implementation, and actual Lyapunov solver. Only
private access in a temporary controller header and logging are substituted.
No production method is extracted and reimplemented in the test harness.

## Environment and repeatability

- Compiler: g++ 14.2.0; C++17, `-O0`, function/data sections.
- Boost headers: 1.86.0.
- Eigen pinned submodule: `9df21dc8b4b576a7aa5c0094daa8d7e8b8be60f0`.
- JSON pinned submodule: `8c391e04fe4195d8be862c97f38cfe10e2a3472e`.
- UBSan flags: `-fsanitize=undefined -fno-sanitize-recover=all -fno-omit-frame-pointer`.
- Controller gains were loaded unchanged from the destination checkout.

The runner supports `--repo` to test an unmodified baseline using the same
test files. The local run reused the target checkout's pinned Eigen/JSON
submodules through `--dependency-repo`; it verifies their commit IDs before
compiling. Neither submodule pin is changed by the proposed patch.

[provenance.json](provenance.json) records paths, hashes, baseline and proposal
identities. The package verification checks that the patch applies to the
pinned target, reproduces the tested candidate files, and leaves the active
review branch unchanged outside the review directory.

## Limits and remaining work

This does not exercise ROS/PX4, logging, hardware timing, incoming measurements,
controller activation, aerodynamic/control-law validity, or flight. The full
nonlinear `run()` path is not used; cached derivatives are deliberately seeded
to isolate the packing contract. No memory-sanitizer result is claimed.

FS-002's quadcopter/biplane yaw-rate derivative mismatch and FS-006's cached
RK-stage derivatives remain open. Both yaw derivative fields are seeded with
the same finite value, so this test neither blesses nor repairs that mapping.
Startup and mode-transition policy need their own destination tests.

Giri should record an accepted implementation commit and its development
environment checks before changing FS-003's status to implemented. Production
build and subsequent SIL/HIL/bench validation remain separate milestones.
