# FS-039 host validation

The host runner compiled the destination MRAC_PID implementation, trajectory implementation and Lyapunov solver with g++ 14.2, pinned Eigen and JSON submodules, and Boost 1.90 headers. A temporary header exposed private members and a silent logger replaced production logging.

The fixture supplied identical finite, nonzero excitation in each profile comparison. It exercised the actual parameter loader, translational and mode-selected rotational control routines, derivative packing, Boost stepper and state unpacker. Each case began with zero estimates and evaluated three consecutive control ticks at a 1 ms step. The diagnostic case changed the nine Gamma scales to 0.01 in a temporary file. Its only purpose was to make an enabled update observable. The harness seeded unrelated filter inputs and zero-filled the callback output before packing to isolate FS-002 and the four unwritten FS-003 tail entries.

| Profile | Rotational mode | Adaptive force norm at tick 2 (N) | Adaptive torque norm at tick 2 (N·m) |
| --- | --- | ---: | ---: |
| Shipped | Quadcopter | 0 | 0 |
| Shipped | Biplane | 0 | 0 |
| Diagnostic | Quadcopter | 0.00897835 | 1.37372 × 10⁻⁶ |
| Diagnostic | Biplane | 0.00897835 | 7.36654 × 10⁻⁷ |

All four cases passed. At tick 0 both profiles had zero corrections. In each diagnostic case all six estimate derivatives were nonzero at tick 0, and all six estimate blocks and both corrections were nonzero by tick 1. The test checked entries for finiteness. [Host output](evidence/controller-host.log)

The manifest test checked the shipped profile, one nonzero block, a nonzero scale times a zero matrix, a malformed dimension and a nonfinite entry. It also checked the archived-file hash. All five cases passed. [Manifest test output](evidence/manifest-test.log)

## Reproduction

From the review checkout with initialized Eigen and JSON submodules, run

```sh
stage=docs/audit-review/2026-12-08/changes/12-fs039-adaptation-profile
python3 "$stage/tests/run_mrac_pid_adaptation.py"
```

If needed, pass `--boost-include` with the directory containing Boost headers. To test the nested proposal in a separate worktree, use

```sh
git worktree add --detach ../fs039-candidate 807b4ec36055b924f6d6a0d0d360721eb1dd2269
git -C ../fs039-candidate apply --check "$PWD/$stage/proposed.patch"
git -C ../fs039-candidate apply "$PWD/$stage/proposed.patch"
python3 "$stage/tests/test_profile_manifest.py" ../fs039-candidate
```

Coverage is limited to finite synthetic inputs at the controller-routine interfaces. The recorded norms establish software behavior under those inputs. The production logger was inspected in source. ROS/PX4 execution, SIL/HIL, flight performance and suitability of enabled gains remain unverified.
