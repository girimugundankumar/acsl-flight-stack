# FS-038 host validation

Four host runs exercised the production QRBP `MRAC_OBSERVER` constructor, `update()`, `run()`, Cash–Karp stepper, trajectory implementation, Lyapunov solver and Boost logger. The host used the destination’s distributed gain file and 10 ms control period. Each case ran in its own process for five samples. The first sample was identical in all four runs. [Test fixture](tests/observer_trace.cpp) · [Runner and assertions](tests/run_observer_audit.py) · [Destination output](evidence/host-destination.txt)

## Paired interventions

The synthetic input held measured position at $(0.02,-0.01,-0.05)$ m, velocity at $(0.010,-0.015,0.005)$ m/s and the position reference at the origin. Attitude and body rates were identical across cases. After one common step, the fixture perturbed one packed estimate, then called the ordinary `update()` and `run()` sequence for four more samples. The position perturbation was $(0.012,-0.009,0.006)$ m and the velocity perturbation was $(0.004,-0.003,0.002)$ m/s. A fourth run instead introduced a persistent $+0.03$ m step in measured $x$. All cases kept the distributed gains.

Each table entry is the largest absolute **component difference from the unperturbed run**, over the four post-intervention samples. Force is the inertial force vector before mixing, torque is the commanded body torque before mixing, thrust is the total thrust magnitude and motor output is the normalized command reported by the four active getters.

| Intervention | Change in own estimated position derivative (m/s) | Change in own estimated velocity derivative (m/s²) | Force (N) | Torque (N·m) | Total thrust (N) | Motor output |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| MRAO estimate | 0.004802 | 0.74946 | 0 | 0 | 0 | 0 |
| Two-layer MRAO estimate | 0.027380 | 7.90457 | 0 | 0 | 0 | 0 |
| Measured position | — | — | 0.938660 | 0.248389 | 0.085455 | 0.044277 |

Each estimate perturbation changed that observer’s gain derivative and its integrated estimate. The other estimate, its derivative, the 202 controller-state entries, all three force and torque components, total thrust, and the four motor outputs agreed exactly with their baseline counterparts at every post-intervention sample. The measured-position run confirmed that these command comparisons detect a change on the feedback path.

## State and log checks

- The first `update()` copied the full measured state to both estimates and seeded the packed states consistently. The constructor had already loaded the five observer gain blocks.
- The test initialized a derivative buffer with NaNs, called the production packing callback and checked all 271 entries for finiteness. It checked each of the eight observer derivative blocks against the corresponding named member. The next `update()` recovered the integrated estimates in both branches.
- All 20 production log rows matched the start-of-step estimates (12 components), gain matrices (51 entries) and five projection flags within the logger’s six-significant-digit formatting precision. The next-sample comparison included every step after the intentional one-time perturbation.
- The stage callback repacks derivatives computed before integration. For all tested entries, the largest scaled discrepancy between the actual next state and $y_k+h f_k$ was $3.16\times10^{-16}$, using $1+|y_k+h f_k|$ as the scale for each entry. FS-006 tracks stage-dependent derivative evaluation.

The same four cases passed after applying the documentation proposal in a separate checkout. The command differences, derivative differences, log checks and initial projection comparisons matched the destination run. [Candidate output](evidence/host-proposal.txt)

## Reproduction

From the review checkout, initialize its Eigen and JSON submodules and run the following with Python 3, a C++17-capable GCC, and the Boost.Log, Thread and Filesystem development libraries available. The fixture uses GCC private access for the single translation unit that injects the perturbation. Production sources and the logger compile normally.

```sh
git submodule update --init src/acsl_flight/include/utils/eigen src/acsl_flight/include/utils/json
stage=docs/audit-review/2026-12-08/changes/13-fs038-observer
python3 "$stage/tests/run_observer_audit.py"
```

To reproduce the proposal check at the reviewed destination, create a disposable worktree from the review checkout and run the same fixture against it.

```sh
git worktree add --detach ../fs038-proposal 807b4ec36055b924f6d6a0d0d360721eb1dd2269
git -C ../fs038-proposal apply --check "$PWD/$stage/proposed.patch"
git -C ../fs038-proposal apply "$PWD/$stage/proposed.patch"
python3 "$stage/tests/run_observer_audit.py" --repo ../fs038-proposal --dependency-repo "$PWD"
```

A non-system Boost installation can be supplied with `--boost-prefix /path/to/prefix`. The runner verifies the Eigen and JSON revisions against the target’s Git submodule pins.

These host cases establish state advancement, telemetry and command dependence for the reviewed software. Independent estimation accuracy, convergence, ROS/PX4 execution and SIL/HIL or flight performance remain unverified.
