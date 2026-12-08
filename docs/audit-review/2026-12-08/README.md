# Flight-stack audit review — December 8, 2026

**Implementation destination:** `girimugundankumar/acsl-flight-stack`, branch
**`dev`**. Requested reviewer/implementer: **Giri**.

This directory is a review handoff. It records candidate corrections developed
against `andrealaffly/ACSL-flightstack-winged` at source base
`8fabec381e4d7c99f294abab89f065e5fe0cb8ee`, through delivery `ed0c3cc`.
The destination was inspected at `807b4ec36055b924f6d6a0d0d360721eb1dd2269`.
These source histories have no merge base in the fetched, non-shallow
repositories. The reference patches are **not directly applicable to this dev
branch**. No destination runtime, gains, build configuration, or controller
implementation is changed by this handoff.

All review material belongs on `dev`; no change targets `main`. Giri should
review each proposal, adapt accepted changes to the current implementation,
and record the resulting implementation commits and tests in this directory.
An `FS-*` or `YAW-*` label is a stable audit identifier, not an existing GitHub
issue number or a claim that an issue has been opened.

## Agreed design and operational requirements

- Design under unsaturated actuation. No enforced thrust percentage, saturation
  compensation, or actuator-feasibility gate is requested. Users handle sizing,
  trajectory selection and saturation avoidance.
- Preserve early Vicon/PX4 measurement acquisition and filtering while the UAV
  remains stationary in the cage. Preserve settled state and frame capture.
- Keep `arm_time` and `start_time` configurable. Both destination and reference
  examples currently use 5 s and 10 s from mission-clock start.
- Direct-MRAC inertia uncertainty and adaptive-gain bounds are separate model
  requirements, not thrust limits. Do not invent their values.
- The physical-inertia adaptation experiment was superseded. The current
  proposal adapts independent controller gains and uses a diagonal reference.
- Earlier reports contain superseded scope and failures. Retain their history;
  use these current requirements and the final reference design for decisions.

## How to review

1. Read [Destination compatibility](Target-Compatibility.md).
2. Use [Change history](Change-History.md) for the nine historical stages and subsequent destination reviews.
3. Review [Decision tracker](Decision-Tracker.md), accept/reject/defer each item,
   then link the implementation commit(s) and destination test results.
4. Use [Target issue register](Target-Issue-Register.md) for all 43 FS and 14 YAW
   records. Reference implementation status is separate from destination status.
5. Browse [File map](File-Map.md) for every cumulative changed path and its
   destination counterpart. [Final reference](reference-final/) contains the
   104 final changed/new files; it is a partial reference snapshot, not a
   replacement checkout or independently buildable repository.
6. Read [Validation and provenance](Validation-and-Provenance.md). Prior host
   results apply to the reference code, not to an unimplemented destination port.

Each stage contains its exact delivered incremental patch, original reports,
and a stage-specific review summary. Stage order captures evolution and
supersession; it is not an instruction to deploy intermediate experiments.
The cumulative reference patch and metadata are under [provenance](provenance/).

## Continued audit of destination dev

[Stage 10 — FS-003](changes/10-fs003-packing/README.md) is a new, directly
targeted review of Giri's QRBP MRAC_PID implementation. Its proposed patch and
tests are separate from the historical reference snapshot. The 212-entry
dimension disagrees with its 208-entry active layout; implementation remains
pending Giri's review. See the stage's validation record for host test results.

Andrea publishes the review commits from his own checkout, with
command-by-command assistance. At the stage-13 review, PR #5 contained stages 10–12 at
`9232f92`, with `dev` as its base. Nested patches are
implementation proposals for Giri to review.

## FS-002 follow-up

[Stage 11 — FS-002](changes/11-fs002-yaw-filter/README.md) confirms the biplane
yaw-filter mapping defect on destination dev and proposes a focused correction
with host regression evidence. It builds on the review published in PR #5 at
`306b879`; no remote publication is performed by this follow-up. The active
source remains unchanged; Giri reviews and implements the nested proposal.

## FS-039 follow-up

[Stage 12 — FS-039](changes/12-fs039-adaptation-profile/README.md) confirms that the shipped QRBP MRAC_PID profile disables adaptation in both modes. It proposes a baseline label and an archived-gain manifest. The host comparison includes a temporary enabled diagnostic profile.

## FS-038 follow-up

[Stage 13 — FS-038](changes/13-fs038-observer/README.md) traces the two QRBP adaptive observers from initialization to the production log. Paired host runs confirmed that the controller uses measured translational feedback. The stage also records two initial observer gain matrices outside the configured projection balls under FS-028.

## FS-026 follow-up

[Stage 15 — FS-026](changes/15-fs026-command-filters/README.md) tests the command generator in the QUADM adaptive backstepping port at PR #6 (`f9e3fab`). Host tests distinguish filter equilibrium at activation from the moving-reference derivative mismatch. The stage includes the applicable fixed, geometric MRAC and hybrid filter profiles.
