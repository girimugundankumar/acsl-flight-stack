# FS-003 — QRBP MRAC_PID integrated-state dimension

**Status: confirmed on destination dev; correction proposed for Giri's review.**
This checkpoint adds review material only. The active controller still has
`NSI=212` until Giri implements an accepted correction.

Unlike stages 01–09, this proposal was prepared directly against
`girimugundankumar/acsl-flight-stack` at
`807b4ec36055b924f6d6a0d0d360721eb1dd2269`. The initial review handoff ends at
`2afe169a59c765e5ede2e855f26b5466a7c1ab92`; its runtime is identical to that base.

## Finding and consequence

[`MRAC_PID.hpp`](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.hpp#L65)
declares 212 scalar integration entries. The active layout in
[`assign_from_rk4()` and `reset_integrator_states()`](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L304)
consumes 208. [`model()`](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L358)
writes those same 208 entries. Indices 208–211 remain unwritten and are neither
unpacked into controller states nor covered by the selective reset.

The initialization of the controller member `dy` does not initialize a separate
array supplied to `model()`. `rk4.do_step` supplies Boost-owned derivative
storage. The callback must write every entry on every call; otherwise unused
tail entries can retain indeterminate or stale values during integration.

The regression makes this defect deterministic by filling each output array
with NaNs before calling the actual callback. It does not intentionally read
uninitialized memory. A failure demonstrates incomplete writes and invalid
tail integration, not a measured flight failure. No out-of-bounds access in the
current 212-entry unpack layout, or specific effect on an active control state,
is established by this finding.

## Active layout

Offsets are zero-based, with the end excluded. Matrices use their production
Eigen storage order. [layout.json](layout.json) records the same mapping and
actual scalar dimensions.

| Packed state | Shape | Scalar interval | Reset on mode-switch event |
| --- | --- | --- | --- |
| `state_roll_d_filter_q` | 2 × 1 | [0, 2) | Preserve |
| `state_pitch_d_filter_q` | 2 × 1 | [2, 4) | Preserve |
| `state_roll_dot_d_filter_q` | 2 × 1 | [4, 6) | Preserve |
| `state_pitch_dot_d_filter_q` | 2 × 1 | [6, 8) | Preserve |
| `state_pitch_d_filter_b` | 2 × 1 | [8, 10) | Preserve |
| `state_yaw_d_filter_b` | 2 × 1 | [10, 12) | Preserve |
| `state_pitch_dot_d_filter_b` | 2 × 1 | [12, 14) | Preserve |
| `state_yaw_dot_d_filter_b` | 2 × 1 | [14, 16) | Preserve |
| `e_tran_pos_I` | 3 × 1 | [16, 19) | Preserve |
| `e_eta_I` | 3 × 1 | [19, 22) | Zero |
| `x_tran_ref` | 6 × 1 | [22, 28) | Preserve |
| `e_tran_pos_ref_I` | 3 × 1 | [28, 31) | Preserve |
| `K_hat_x_tran` | 6 × 3 | [31, 49) | Preserve |
| `K_hat_r_tran` | 3 × 3 | [49, 58) | Preserve |
| `Theta_hat_tran` | 30 × 3 | [58, 148) | Preserve |
| `e_omega_ref_I` | 3 × 1 | [148, 151) | Zero |
| `omega_ref_rot` | 3 × 1 | [151, 154) | Zero |
| `K_hat_x_rot` | 3 × 3 | [154, 163) | Zero |
| `K_hat_r_rot` | 3 × 3 | [163, 172) | Zero |
| `Theta_hat_rot` | 12 × 3 | [172, 208) | Zero |

The count is 16 filter states + 129 translational states/gains + 63 rotational
states/gains = **208**. The integrated-member structure also declares four
unused two-state filter vectors: quadcopter yaw/yaw-rate and biplane
roll/roll-rate. They have no `csm` use in this controller implementation or its
logger, and none appears in any of the three packing routines. Counting every
declared member instead would give 216, not 212. Adding unused filter dynamics
is not justified by the present implementation.

## Proposed change

[proposed.patch](proposed.patch) changes the declared array size to 208 with a
counting comment, and adds two host regression files under
`src/acsl_flight/test/`. It does not change the active block order, controller
equations, gains, selective reset choices, mission timing, or actuator policy.
The existing `NSI` macro convention is retained to keep this correction focused.

The patch includes these production/test paths:

- `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.hpp`
- `src/acsl_flight/test/run_mrac_pid_packing_test.py`
- `src/acsl_flight/test/test_mrac_pid_packing.cpp`

Readable test copies are also in [tests](tests/); the patch carries the files
at their intended repository locations. Giri can review and implement this
proposal as a separate commit, for example:
`fix(control): correct QRBP MRAC_PID state dimension (FS-003)`.

## Related issues remain open

- **FS-002:** at scalar interval [14, 16), the state is the biplane yaw-rate
  filter but the callback currently packs `internal_state_yaw_dot_d_filter_q`.
  This mismatch is observed in the destination source. The FS-003 test sets
  both derivative fields to the same finite value to isolate dimension
  coverage; it cannot validate their semantic selection. A focused yaw test
  and correction should be the next checkpoint.
- **FS-006:** `model()` still ignores its supplied stage state and packs cached
  derivatives. A constant-derivative packing test does not validate RK4 order
  for the nonlinear controller or implement stage recomputation.
- **YAW-04:** deterministic startup of all controller members still needs a
  destination-specific implementation. This test seeds the fields it reads.
- This review covers one QRBP controller. Other controller dimensions and
  transition policies are not certified by its result.

## Reproduce after implementing the proposal

From a clean, appropriate checkout, inspect the patch and check applicability
before applying it. A changed destination requires review of the diff again.

```sh
git apply --check docs/audit-review/2026-12-08/changes/10-fs003-packing/proposed.patch
git apply docs/audit-review/2026-12-08/changes/10-fs003-packing/proposed.patch
git submodule update --init
python3 src/acsl_flight/test/run_mrac_pid_packing_test.py
python3 src/acsl_flight/test/run_mrac_pid_packing_test.py --sanitize
```

These host commands require Python 3, g++ with C++17, the pinned Eigen/JSON
submodules, and Boost headers. If Boost is outside the system include path,
append `--boost-include /path/containing/boost`. They can be run in a Linux
development environment; they are not a Windows/ROS/PX4 build procedure.

See [Validation.md](Validation.md) for actual results and their limits. Keep
FS-003 open for destination implementation until Giri records its implementation
commit and validation in the [decision tracker](../../Decision-Tracker.md).
