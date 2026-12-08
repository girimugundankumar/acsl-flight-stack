# Common control-frame initialization

This implementation serves **QUADM, QRBP and X8** through the normal-flight
odometry and control nodes. It fixes the shared startup-heading transformation,
state handoff and activation gate. This shared-frame change does not alter
controller-specific laws or gains. Separate controller corrections are documented
in [YAW-05–08 corrections](Yaw-05-08-Corrections.md).

## Frame contract

Let N be the incoming gravity-aligned world frame and B the physical body FRD
frame. The PX4 quaternion is body-to-world. Define a local control frame L using
the captured world position p0 and heading psi0:

| Mode | World-to-control rotation Q | Position | Orientation |
|---|---|---|---|
| startup_heading | Rz(-psi0) | Q (pN - p0) | Q R_NB |
| world | Identity | pN - p0 | R_NB |

World-frame velocity is transformed by Q. BODY_FRD velocity is first converted
using the measured body-to-world quaternion. Physical body angular rates are
passed through unchanged. Body inertia, actuator allocation and gravity remain
in their existing physical conventions.

The quaternion correction is **left multiplication**, q_LB = q_LN * q_NB.
Roll and pitch are retained; every published Euler angle is derived from q_LB.
No Euler component or measured rate is independently forced to zero.

Accepted input combinations:

| pose_frame | velocity_frame | Interpretation |
|---|---|---|
| NED | NED | Position, orientation and velocity share N |
| FRD world | FRD world | Position, orientation and velocity share the arbitrary-heading world frame |
| NED or FRD world | BODY_FRD | Linear velocity is converted from physical body axes |

Unknown frames and mixed NED/FRD-world combinations are rejected because their
relative heading is not given by the message.

## Trajectory coordinates are explicit

The polynomial trajectory is authored in the **selected control frame**.
Position, velocity, acceleration and heading references generated from that
trajectory therefore already share the measurement frame; there is no second,
implicit rotation of the trajectory.

In startup_heading mode, positive local x follows the captured heading.
Consequently, horizontal paths rotate with the launch heading. Existing routes
intended to follow fixed incoming-world axes should use world mode or be
converted to the local frame before use. Absolute world-coordinate paths also
require conversion to displacement from p0; changing this setting is not a
geographic waypoint conversion.

In world mode, yaw zero means incoming-world yaw zero, not initial vehicle
heading. For a heading relative to startup, its world reference must include
psi0. External wind/reference vectors must also use the selected frame.

## Configuration

The optional OdometryInitialization JSON section accepts:

| Key | Default | Meaning |
|---|---:|---|
| control_frame | auto | auto, startup_heading or world |
| trajectory_frame | control | Only control is accepted |
| stable_window_s | 1.0 | Continuous stationary acquisition interval |
| min_samples | 20 | Minimum distinct samples in that interval |
| odometry_timeout_s | 0.25 | Maximum receipt age and allowed acquisition gap |
| max_linear_speed_m_s | 0.15 | Stationary acquisition / arming speed limit |
| max_angular_speed_rad_s | 0.15 | Stationary acquisition / arming rate limit |
| max_position_change_m | 0.05 | Acquisition displacement and prearm origin-displacement limit |
| max_attitude_change_rad | 0.0872664626 | Acquisition attitude change limit, approximately 5 degrees |

auto chooses startup_heading when mocap or VIO is enabled and world otherwise.
The choice can be overridden without changing the localization source.
Legacy JSON files without this section receive the defaults.

Positive finite limits, at least two samples, an acquisition window at least as
long as the timeout, and a meaningful attitude-change threshold are required.
The defaults are engineering choices for validation on the deployed sensor
stream; noisy measurements may inhibit capture rather than start control with an
unreliable reference.

## Acquisition and state handoff

1. Validate finite position, linear velocity, angular velocity and quaternion.
   Reject gross quaternion norms outside [0.5, 1.5]; normalize accepted samples.
2. Accept monotonically increasing sample timestamps. Duplicates and reordered
   older samples do not refresh the receipt time. If timestamp_sample is zero,
   timestamp is used. A sample timestamp in the future relative to its message,
   or older than the configured timeout within the PX4 clock, is rejected.
3. Require stationary speeds, bounded position/orientation changes, and a
   continuous window in **both source and local steady-clock time**. A queued
   message burst cannot stand in for the elapsed stationary interval.
4. Capture p0 and psi0 once at the end of that window. Startup-heading capture
   also requires the horizontal body-forward projection to have norm >= 0.1,
   avoiding an ill-defined heading near a vertical attitude.
5. Publish a complete corrected snapshot under one mutex. The controller reads
   exactly one snapshot for all its inputs. Scalar getters remain available for
   compatibility; scalar setters invalidate readiness and must not publish
   flight-control state.

Capture is independent of the control start time. Frozen capture metadata is
logged: source timestamp, p0, psi0, input pose frame and estimator reset counter.
The source reference remains fixed during flight.

A source frame/reset change before capture restarts acquisition. A pose-frame
change or reset_counter change after capture is latched as a reference fault.
The process must be restarted to establish a new frame; there is no in-flight
automatic recentering.

Freshness additionally uses local steady-clock receipt age. No claim is made
that this detects a constant upstream transport delay without clock
synchronization; replay and transport latency must be validated on the target.

## Activation and faults

The mission clock now uses steady_clock rather than an integer-truncated ROS
timestamp. The existing configured arm/start/end schedule is retained.

- Before arm time, stream offboard heartbeats and zero motor commands.
- Require a continuous prearm stream of at least one second, a captured fresh
  state, small displacement from the captured origin and stationary speed/rates
  at the configured arm time. A missing/invalid reference inhibits the mission.
- After arming, preserve the existing minimum-thrust idle interval.
- Begin controller execution at start_time using the validated snapshot.
  Controller construction retains each algorithm's existing initial conditions;
  this change does not introduce per-controller filter/adaptation reset laws.
- Reject delayed launches, backwards mission time and an excessive timer gap
  after arming. There is no automatic retry that jumps into a later trajectory
  segment.
- Recheck both the consumed snapshot's freshness and the latest reference
  validity before publishing a computed command.
- After an activation/odometry fault, latch abort and cease actuator and
  offboard-heartbeat publications. Do not force an airborne disarm.
- Normal scheduled completion retains zero-command and disarm retries.

Fault behavior relies on PX4's configured offboard-loss handling. Verify
COM_OF_LOSS_T and COM_OBL_RC_ACT on the actual vehicle and test takeover.
This change neither configures those parameters nor confirms mode/arm command
acceptance. The latter remains a separate integration task.

PX4 reference:
https://docs.px4.io/v1.15/en/flight_modes/offboard

## Build mode and tests

The base repository still selects SIMULATION_LOCKSTEP=1 in global_config.hpp
and QUADM/NMPC in control_config.hpp. These selections are not changed by this
patch. A flight build must select SIMULATION_LOCKSTEP=0 and the intended platform
and controller (for the reported flight: QUADM/MRAC_GEOMETRIC), then rebuild.

Lockstep continues to pass simulator state directly to the controller. It does
not exercise this odometry initialization path and is not evidence that this
flight path has passed.

Initialize the pinned Eigen and JSON submodules, then run:

~~~bash
python3 src/acsl_flight/test/run_common_frame_tests.py --adapters
python3 src/acsl_flight/test/run_common_frame_tests.py --sanitize --adapters
~~~

The first tests compile production ControlFrame, vehicle_states and
FlightActivation code directly. They include heading/tilt sweeps, randomized
frame/kinematic invariants, malformed input, timestamp ordering, reset handling,
concurrent snapshots and activation cases.

Adapter tests compile the real read_pix.cpp and control.cpp with TEST-ONLY ROS
transport and controller substitutes, for four and eight motors. They verify
callback-to-snapshot-to-controller wiring and publication decisions. They do not
validate ROS/DDS, the actual controller algorithms, PX4 hardware or flight.

Configuration tests compile the real JSON reader and exercise current, legacy,
explicit-frame and invalid configurations.

The core test is also registered as control_frame_tests in the package CMake
BUILD_TESTING block. Stub headers are used only by the standalone test runner,
not the production target.

For a ptrace-based execution environment that prevents LeakSanitizer from
starting, ASAN_OPTIONS=detect_leaks=0 permits AddressSanitizer and
UndefinedBehaviorSanitizer checks; this does not constitute a leak check.

Required deployment validation: full normal-flight ROS build, actual odometry
replay, PX4 mode/arm acceptance and fault takeover, nominal-controller tests,
restrained bench checks, and closed-loop SIL/HIL through this odometry path.

## Controller-state handoff (YAW-04)

Early acquisition and the configurable cage waiting period remain intentional.
Arming and first control do not recapture the frame or reset sensor filtering.
The controller reference models and command filters are initialized consistently
at their first actual calculation, as described in
[Controller activation states](Yaw-04-Controller-Initialization.md).
