# Updated flight-stack yaw and initialization audit

Repository: `andrealaffly/ACSL-flightstack-winged`  
Base commit: `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`  
Prepared: December 7, 2026 (America/New_York). This update describes the supplied local patch; it has not been pushed.

This updates the focused yaw audit and preserves IDs YAW-01 through YAW-08. It does not replace or claim to reconcile the entire earlier Batch 7 audit inventory. “Implemented” below means code corrected and standalone regressions passed; production build and target validation remain pending.

| ID | Priority | Updated status | Evidence / remaining action |
|---|---|---|---|
| YAW-01 | Critical | Implemented; target validation pending | `include/read_pix/control_frame.hpp` now left-multiplies the measured body-to-world quaternion by the frozen world-to-control yaw quaternion. Heading/tilt sweeps and randomized invariants pass. |
| YAW-02 | Critical | Implemented; mission frame confirmation pending | The same Q transforms p−p0 and world velocity; BODY_FRD velocity is converted first. Body rates remain physical. `OdometryInitialization.control_frame` selects a documented common frame; trajectories are explicitly in control coordinates. Existing mission coordinates must be checked. |
| YAW-03 | High | Implemented; target validation pending | All Euler components derive from the corrected quaternion. Measured velocities and body rates are retained during acquisition; readiness is separate from numeric state. |
| YAW-04 | High | Shared acquisition/activation implemented; controller-specific initialization remains open | Continuous stable capture occurs once before arming. Freshness, stationarity, sample order, frame identity and estimator resets are checked. Activation uses a one-shot state machine. Individual controller filters, integrators, reference/adaptive states retain existing initialization; their warm-start consistency still requires review. |
| YAW-05 | High | **Open; unchanged** | QUADM and QRBP MRAC_GEOMETRIC rotational feedforward contains `J*(omega.cross(J*omega)-alpha_d)`. Re-derive cancellation, derivative conventions and adaptive matching against the proof; do not treat the frame patch as its correction. |
| YAW-06 | Design limitation | **Open; unchanged** | The smooth geometric attitude error has a zero restoring term at an exact 180° pure yaw error. Validate near-antipodal behavior; use a justified hybrid design if recovery from every orientation is required. |
| YAW-07 | High | **Open; unchanged** | PID-family force-to-attitude construction uses full current-body rotation as an absolute desired-angle construction. Correct independently and verify finite-angle behavior. |
| YAW-08 | Medium / latent | **Open; unchanged** | PID-family quaternion component assignment overwrites q.z instead of assigning q.x. This was not the reported MRAC_GEOMETRIC cause. |
| YAW-09 | High | Implemented; target concurrency validation pending | `vehicle_state_snapshot` is published/read under one mutex. The control node consumes a single snapshot. Legacy scalar setters invalidate readiness. Concurrent publication regression passes. |
| YAW-10 | High | Implemented; PX4 takeover validation pending | `FlightActivation` uses steady mission time, continuous prearm publication, health/readiness checks and no late restart. Faults stop actuator and heartbeat publication; normal completion retains disarm retries. Confirm actual PX4 mode/arm acceptance and offboard-loss response. |
| YAW-11 | High / validation | **Open deployment gate** | Full ROS build, actual controller/platform binaries, deployed stream replay and normal-path SIL/HIL/flight remain untested. Existing lockstep selection bypasses the corrected path. |
| YAW-12 | Medium / mission contract | Explicit contract implemented; mission migration pending | Startup-heading paths rotate with launch heading; world mode retains incoming horizontal axes. `trajectory_frame` currently accepts only `control`. No implicit absolute waypoint or external world-vector conversion is provided. |

## Additional observations retained from the review

- Motor clipping can change the realized roll/pitch/yaw/total-thrust balance during large yaw maneuvers. Log requested and realized wrench; assess allocation priorities and adaptation/anti-windup against applied commands.
- Trajectory heading transitions from a stored yaw to velocity-direction yaw may produce an onset transient. Smooth/govern heading with consistent derivatives where required.
- Euler PID finite-angle dynamics require the appropriate Euler/body-rate Jacobian treatment or a body-rate/geometric formulation.
- Match the students' deployed revision, localization configuration, flight logs and actual controller selection to the reviewed source before assigning the recorded failure to one cause.

## Closure evidence and next order

The supplied patch touches the common normal-flight path used by QUADM, QRBP and X8. Validation passed 11,255 checks in both normal and ASan/UBSan runs (leak detection disabled), including production core code, actual node adapters with test substitutes, and the actual configuration reader. See `Validation_Results.md` for boundaries and logs.

Next: complete the normal-flight build/replay/bench gates; correct and verify YAW-05 against the MRAC design; address controller initialization and remaining controller-specific defects; then conduct closed-loop heading and commanded-yaw sweeps with the actual allocation and limits. Gain retuning should follow structural corrections.

## Source map in the supplied patch

- Frame policy, validation and capture: `src/acsl_flight/include/read_pix/control_frame.hpp`
- Actual PX4 callback: `src/acsl_flight/src/read_pix/read_pix.cpp`
- Coherent state: `src/acsl_flight/include/vehicle_class/vehicle_class.hpp` and corresponding `.cpp`
- Activation policy: `src/acsl_flight/include/control/flight_activation.hpp`
- Actual control/publication path: `src/acsl_flight/src/control/control.cpp`
- Configuration: `src/acsl_flight/src/flight_params/flight_params.cpp` and `params/flight_params/flight_main_params.json`
- Frame/deployment contract: `docs/Common-Frame-Initialization.md`
- Executable regression entry point: `src/acsl_flight/test/run_common_frame_tests.py`
