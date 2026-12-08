# FS-002 — QRBP MRAC_PID biplane yaw-acceleration filter

**Confirmed on destination dev; correction proposed and host-tested. Pending Giri's review and implementation.**

Destination: `girimugundankumar/acsl-flight-stack:dev` at
`807b4ec36055b924f6d6a0d0d360721eb1dd2269`. This review extends PR #5's observed
head `306b879584355f2973a24a2310aa6d9a795b620e`, including stage 10 (FS-003).
Active source is identical between these two revisions. This stage adds only
review material; its nested source patch is an implementation proposal.

## Finding

The eighth two-state filter occupies packed indices **14–15**. The unpacker
assigns this pair to `csm.state_yaw_dot_d_filter_b`. The command routine computes
`cim.internal_state_yaw_dot_d_filter_b`, but `model()` packs the q-suffixed
member into this slot. The q-suffixed member has no producer in this controller.
Its original contents are indeterminate, not established zero values.

The suffixes identify quadcopter (`q`) and biplane (`b`) frames. Quadcopter yaw
rate and acceleration come directly from the user trajectory. There is no
active quadcopter yaw-acceleration filter block that should supply the biplane
state. This is a mapping defect, not a choice between two valid yaw estimates.

Pinned source: [packing callback](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L358),
[command routine](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L521).

## Intended mapping and proposed correction

| Packed indices | State | Required derivative |
| --- | --- | --- |
| 0–1 | `state_roll_d_filter_q` | `internal_state_roll_d_filter_q` |
| 2–3 | `state_pitch_d_filter_q` | `internal_state_pitch_d_filter_q` |
| 4–5 | `state_roll_dot_d_filter_q` | `internal_state_roll_dot_d_filter_q` |
| 6–7 | `state_pitch_dot_d_filter_q` | `internal_state_pitch_dot_d_filter_q` |
| 8–9 | `state_pitch_d_filter_b` | `internal_state_pitch_d_filter_b` |
| 10–11 | `state_yaw_d_filter_b` | `internal_state_yaw_d_filter_b` |
| 12–13 | `state_pitch_dot_d_filter_b` | `internal_state_pitch_dot_d_filter_b` |
| 14–15 | `state_yaw_dot_d_filter_b` | `internal_state_yaw_dot_d_filter_b` |

[proposed.patch](proposed.patch) makes this last mapping correct and explicitly
zeros the eight active filter derivatives, the unused q-yaw derivative, and
the q/b desired-rate working vectors in `init()`. The latter are read by the
existing cascade before their first assignment. Initializing them defines
first-use behavior without selecting a new cascade discretization. The unused
member is retained for compatibility; it is not made an active filter.

The numerical states still begin at zero through the existing integration
array and unpack path. This limited initialization is not a complete YAW-04
activation policy or command-equilibrium initialization. No parameter
estimation, gain tuning, mission timing or actuator logic is added or changed.

## Filter equation and verification target

Writing the two-state acceleration filter as `x_b`, its implemented RHS is

\[
\dot{x}_b = \begin{bmatrix}-50 & -2500\\1 & 0\end{bmatrix}x_b
             + \begin{bmatrix}1\\0\end{bmatrix}v_b,
\qquad a_b = \begin{bmatrix}375 & 0\end{bmatrix}x_b.
\]

Here `v_b` is the **retained** desired biplane yaw-rate working value when the
routine is entered. The current routine refreshes that value later (FS-007).
For `x_b=(0.01,-0.002)` and `v_b=0.6`, the expected derivative is `(5.1,0.01)`.
With the current held RHS and a 1 ms step, the expected state is
`(0.0151,-0.00199)` and the subsequently evaluated acceleration is `5.6625`.
These checks verify the existing equations and mapping, not their design adequacy.

The test uses distinct values for every q/b derivative block and an unrelated
q-yaw sentinel. It exercises the actual command routine, model callback,
Boost stepper, unpacker and selective reset; it also propagates a nonzero yaw
command from zero filter states across three control ticks. See
[Validation.md](Validation.md) for results and limitations.

## Dependencies and open work

- **FS-003:** separate 212-to-208 dimension correction. This FS-002 patch applies
  independently to pinned dev and composes with stage 10. Apply/review both
  proposals before treating the full integration array as corrected. The raw
  dev test prezeros the stepper output to isolate its unrelated four-entry tail.
- **FS-006:** cached derivatives still make these RK4 calls a held-RHS update.
  No RK4 convergence or sampled closed-loop stability is established here.
- **FS-007:** prior-sample cascade ordering remains. Initializing its retained
  inputs removes the first-use ambiguity in these specific vectors only.
- **FS-026:** filter scale and command/derivative consistency remain open.
- **YAW-04:** full startup, mode-transition and reference-state policies require
  destination-specific review. The selective reset test proves preservation of
  filter states, not safe physical switching or a full flight transition.
- ROS/PX4 production builds, target timing, SIL/HIL and flight are untested.

No other issue status is closed. Giri should record an accepted source commit
and destination validation in the [decision tracker](../../Decision-Tracker.md).
Suggested implementation commit: `fix(control): correct biplane yaw filter mapping (FS-002)`.

## Reproduce in a development checkout

Review each diff before applying it; use an isolated checkout with the pinned
source or recheck compatibility with newer dev. These commands implement the
proposal locally, unlike importing the outer review-only commit.

```sh
git apply --check docs/audit-review/2026-12-08/changes/11-fs002-yaw-filter/proposed.patch
git apply docs/audit-review/2026-12-08/changes/11-fs002-yaw-filter/proposed.patch
git submodule update --init
python3 src/acsl_flight/test/run_mrac_pid_yaw_filter_test.py
python3 src/acsl_flight/test/run_mrac_pid_yaw_filter_test.py --sanitize
```

The Linux host runner needs Python 3, g++ C++17, pinned Eigen/JSON and Boost
headers; use `--boost-include /path/containing/boost` if necessary. For the
combined regression also apply the stage-10 proposal and run its packing test.
