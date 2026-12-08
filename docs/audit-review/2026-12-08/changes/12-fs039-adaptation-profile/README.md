# FS-039 — QRBP MRAC_PID ships with adaptation disabled

**P2 · Configuration and run reporting · Confirmed on destination dev · Open for Giri’s disposition.**

At destination `807b4ec`, selecting QRBP `MRAC_PID` with the distributed gain file runs the reference models and baseline controller with zero adaptive force and torque. This matters when attributing tracking performance to adaptation. The checked-in build selects QRBP `MRAC_OBSERVER`, which has its own implementation. The destination `src` tree matched the stage-11 handoff and PR #5 head `6dcc8b0` at review time. [Build selection](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/config/global_config.hpp#L78-L107)

## Effective gains and controller behavior

The constructor loads a fixed JSON path. Each Gamma block contains an identity matrix and a scalar multiplier of zero. The loader multiplies every matrix entry by that scalar. [Gain file](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/params/control_algorithms/qrbp/MRAC_PID/gains_MRAC_PID.json) · [Constructor and gain mappings](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L56-L116) · [Scaling helper](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/include/utils/flightstack_helpers/helper_functions.hpp#L210-L227)

| Loop or mode | Γx order | Γr order | ΓΘ order | Effective matrices |
| --- | ---: | ---: | ---: | --- |
| Translation, both modes | 6 | 3 | 30 | All zero |
| Quadcopter rotation | 3 | 3 | 12 | All zero |
| Biplane rotation | 3 | 3 | 12 | All zero |

Every estimate derivative has its corresponding Γ as a left factor. For finite intermediate values those derivatives vanish even at nonzero tracking error. The packed estimates start at zero. The adaptive force and torque are linear in these estimates, so they remain zero as well. On a mode switch the reset preserves translational estimates and clears rotational estimates. With other initial estimates, zero Γ would freeze the estimates between resets and could leave a nonzero correction. [Initialization](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L120-L126) · [Reset and unpack](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L296-L353) · [Translation](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L487-L521) · [Biplane rotation](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L681-L705) · [Quadcopter rotation](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID.cpp#L756-L779)

The baseline includes feedback, reference-model feedforward and dynamic inversion. It can produce substantial force and torque with the adaptive contribution identically zero. Controller selection and good tracking alone are insufficient evidence of adaptation.

## Proposed disposition

Label the shipped profile **adaptation-disabled baseline**. The existing logger attempts to copy the gains to `MRAC_PID/params/` and logs each component of adaptive force and torque. Its constructor copies the file before the controller independently reads it. An archived copy is evidence of the profile present at copy time. Exact run attribution assumes the gain file remained stable through startup. [Gain archival](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID_logger.cpp#L265-L300) · [Force channels](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID_logger.cpp#L388-L390) · [Torque channels](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_PID/MRAC_PID_logger.cpp#L442-L444)

[proposed.patch](proposed.patch) adds a README beside the gains and a post-run script that summarizes the archived profile. For each of the nine blocks the manifest reports dimensions, scale, maximum absolute effective entry and number of nonzero effective entries. The SHA-256 identifies the exact archived file. Preserve that file alongside the manifest to reconstruct the matrices. [Shipped-profile manifest](evidence/shipped-manifest.json)

## Evidence and closure

The focused host test exercised the destination control routines in both modes. All six active estimate derivatives, all six estimate blocks and both adaptive command vectors remained zero with the shipped profile, while baseline force and torque were nonzero. A synthetic positive control drove updates and nonzero adaptive commands under the same inputs. [Validation](Validation.md)

Giri can close the baseline-reporting item by accepting the baseline designation, recording the destination implementation and attaching a representative run with its archived gains, effective-gain manifest and adaptive-command channels. If an enabled profile is distributed or used for a performance comparison, retain its separate run record, demonstrate the intended updates under excitation, and validate that profile for its intended use. The synthetic profile only tests observability of the difference.
