# Flight-stack yaw initialization and control audit

Repository: **andrealaffly/ACSL-flightstack-winged**  
Reviewed commit: **8fabec381e4d7c99f294abab89f065e5fe0cb8ee** (remote HEAD verified during this review).  
Date: December 7, 2026, America/New_York.  
Reported case: **QUADM, MRAC_GEOMETRIC, actual flight**. QRBP was also inspected.

## Finding and scope

There is a confirmed defect in the shared yaw-reset operation. It changes the apparent body axes while the controller continues to use the physical body's angular rates, inertia, and actuator allocation. It can swap roll and pitch feedback and reverse their signs. This is a strong, directly reproducible explanation for sensitivity to initial heading when the yaw-zeroing branch is enabled.

All controllers using this normal-flight odometry path are exposed; this does not prove that every controller fails in every configuration. The branch is enabled when mocap or VIO is selected. With both disabled, yaw is preserved. The compiled controller, configuration, and source revision used in the students' flights still need to be matched to this snapshot.

A second confirmed concern is in the QUADM and QRBP MRAC_GEOMETRIC rotational feedforward expression. Its gyroscopic term is scaled by inertia twice, and its acceleration feedforward has the wrong sign for exact accelerating-reference tracking with zero feedback and adaptation.

No repository source was modified. This is a source review and reproducible numerical analysis, not a complete controller build, closed-loop simulation, or flight validation. Flight logs and the deployed binary were not available.

## Evidence map

All paths below refer to the reviewed commit. The findings are new focused audit entries, not a replacement for previous batch audit inventories.

| ID | Priority / nature | Evidence | Consequence |
|---|---|---|---|
| YAW-01 | Critical, confirmed | read_pix.cpp:180,262 | Right multiplication changes body axes rather than the world heading reference. |
| YAW-02 | Critical, coupled frame remedy | read_pix.cpp:273–285 | Position and velocity remain in the original world frame; gyro remains in the physical body frame. A world-frame reset must transform the complete state consistently. |
| YAW-03 | Confirmed acquisition inconsistency | read_pix.cpp:183–206 | Published Euler yaw is forced to zero even when the published quaternion implies nonzero yaw. |
| YAW-04 | High, initialization robustness | read_pix.cpp:155–247,331; control.cpp:214–275 | Offsets are overwritten until control start; controller activation is time-based, without a shared reference-ready gate. |
| YAW-05 | High, confirmed MRAC feedforward discrepancy | QUADM MRAC_GEOMETRIC_TD.cpp:542,577–582; QRBP MRAC_GEOMETRIC.cpp:567,602–608 | Gyroscopic scaling and acceleration sign do not match rigid-body torque balance. |
| YAW-06 | Inherent large-error limitation | QUADM MRAC_GEOMETRIC_TD.cpp:549–561 | The attitude restoring term vanishes at an exact 180-degree pure yaw error. |
| YAW-07 | High, separate PID-family defect | QUADM PID_TD.cpp:203–219; QRBP PID_OMEGA.cpp:216–235, MRAC_OMEGA.cpp:480–499, MRAC_OBSERVER.cpp:482–501 | Current-body force components are interpreted as absolute desired Euler angles. |
| YAW-08 | Confirmed latent assignment defect | QUADM PID_TD.cpp:130–134; analogous QRBP Euler controllers | q1 is assigned to q.z(), then overwritten by q3; q.x() is not assigned there. This is not the cause in MRAC_GEOMETRIC. |

Source links:
- [Shared odometry callback](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/read_pix/read_pix.cpp#L143)
- [QUADM MRAC state ingestion](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L237)
- [QUADM MRAC rotational control](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L545)
- [QRBP MRAC state ingestion and aerodynamics](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L225)
- [QUADM PID command construction](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L203)
- [PX4 message definition included in the repository](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/px4_msgs/msg/VehicleOdometry.msg)
- [PX4 official VehicleOdometry documentation](https://docs.px4.io/main/en/msg_docs/VehicleOdometry)

## 1. Preserve physical roll and pitch; do not erase them

Let N be the incoming gravity-aligned world frame, B the physical FRD body frame, and

\[
R_{N\leftarrow B}=R_z(\psi)R_y(\theta)R_x(\phi).
\]

The incoming quaternion maps body components into the world frame. Angular velocity is expressed in B. This is stated both in the repository's PX4 message definition and the official PX4 documentation.

A legitimate local heading frame L has its origin at the captured initial position and its horizontal axes rotated by the captured heading \(\psi_0\). Define

\[
Q=R_{L\leftarrow N}=R_z(-\psi_0).
\]

Then the correct attitude is

\[
R_{L\leftarrow B}=Q R_{N\leftarrow B}
=R_z(\psi-\psi_0)R_y(\theta)R_x(\phi).
\]

Away from the Euler singularity, this removes the heading offset while preserving physical roll and pitch exactly. It does not neglect them: the full measured orientation participates in the multiplication.

Zeroing the entire initial attitude with \(R_0^{\rm T}R\) would create a different, potentially tilted frame. Its gravity would be \(R_0^{\rm T}g e_3\). For an initial 20-degree roll, that vector is approximately \((0,3.355,9.218)\) m/s², not \((0,0,9.81)\). The controllers explicitly assume a gravity-aligned world frame. Independent Euler-angle subtraction would not correctly implement a general relative rotation either.

## 2. The present multiplication changes the wrong frame

The code executes the following in BOTH acquisition and subsequent correction:

~~~cpp
zeroed_quaternion =
    quaternion_pix * stateMachine.corrections.yaw_quaternion.inverse();
~~~

In rotation matrices, it produces

\[
\widetilde R=R_{N\leftarrow B}R_z(-\psi_0)=R Q,
\]

instead of \(Q R\). These operations generally do not commute.

One could interpret \(R Q\) as a fixed relabeling of the body axes, but then all body quantities must follow: \(\widetilde\omega=Q^{\rm T}\omega\), \(\widetilde J=Q^{\rm T}JQ\), and \(\widetilde\tau=Q^{\rm T}\tau\), including the actuator allocation and aerodynamic geometry. The code does none of that.

The inconsistency is visible directly in the kinematics:

\[
\dot{\widetilde R}=R\widehat{\omega}Q
=\widetilde R\,\widehat{Q^{\rm T}\omega},
\]

while the downstream models use \(\dot{\widetilde R}=\widetilde R\widehat{\omega}\).

A subtle point: the current right multiplication preserves the thrust axis, since \(Qe_3=e_3\), and hence \(\widetilde R e_3=R e_3\). Some translational or hover checks can therefore look reasonable while rotational feedback is inconsistent.

### Reproduced counterexamples

Capture the reference while level at heading \(\psi_0\), then apply a physical 10-degree roll at the same heading:

| Captured heading | Current reported roll | Current reported pitch | Current reported yaw | Correct local roll, pitch, yaw |
|---:|---:|---:|---:|---|
| 0° | 10.000° | 0.000° | 0.000° | (10°, 0°, 0°) |
| 30° | 8.682° | 4.981° | 0.378° | (10°, 0°, 0°) |
| 60° | 5.038° | 8.649° | 0.381° | (10°, 0°, 0°) |
| 90° | 0.000° | 10.000° | 0.000° | (10°, 0°, 0°) |
| 120° | −5.038° | 8.649° | −0.381° | (10°, 0°, 0°) |
| 180° | −10.000° | 0.000° | 0.000° | (10°, 0°, 0°) |

Using the actual checked-in QUADM inertia, proportional gains, and weighted geometric error, with a level desired attitude and isolating the proportional contribution:

- At 0°, the roll torque is approximately **−0.430406 N·m**.
- At 90°, the torque shifts primarily to pitch: approximately **−0.378756 N·m**.
- At 180°, the roll torque becomes **+0.430406 N·m**.

These are pre-allocation proportional torque calculations, not complete controller outputs. They demonstrate axis mixing and feedback-sign reversal independently of adaptation, filtering, or motor saturation.

A nonlevel capture is inconsistent even internally: input Euler angles (20°,10°,70°) produce a corrected quaternion implying approximately (−2.968°,22.080°,−2.347°), while the acquisition branch publishes Euler angles (−2.968°,22.080°,0°). MRAC_GEOMETRIC uses the quaternion, so overwriting only the scalar yaw cannot fix it.

## 3. Recommended common remedy: one explicit control frame

For the intended zero-heading local frame, transform the complete state:

\[
p_L=Q(p_N-p_{0,N}),\qquad v_L=Qv_N,\qquad
R_{L\leftarrow B}=Q R_{N\leftarrow B},\qquad
\omega_B\ \text{unchanged}.
\]

Gravity remains \(g e_3\), and physical body inertia and motor allocation remain unchanged. For world-frame linear velocity, an illustrative implementation is:

~~~cpp
// Preconditions: valid synchronized odometry, declared compatible frames,
// a frozen p0_N and psi0, and a finite nonzero quaternion.
const Eigen::Quaterniond q_NB =
    Eigen::Quaterniond(msg->q[0], msg->q[1], msg->q[2], msg->q[3]).normalized();
const Eigen::Quaterniond q_LN(
    Eigen::AngleAxisd(-psi0, Eigen::Vector3d::UnitZ()));
const Eigen::Matrix3d Q = q_LN.toRotationMatrix();

const Eigen::Quaterniond q_LB = (q_LN * q_NB).normalized();
const Eigen::Vector3d p_L = Q * (p_N - p0_N);
const Eigen::Vector3d v_L = Q * v_N;
const Eigen::Vector3d omega_B = measured_body_angular_velocity;

// Derive every published Euler angle from q_LB.
// Publish position, velocity, quaternion, Euler angles, rates and timestamp
// as one coherent sample.
~~~

This is a design sketch, not a tested drop-in patch. If velocity is body-fixed, convert it first: \(v_L=R_{L\leftarrow B}v_B\). Reject unknown or unsupported frame combinations rather than assuming every message is NED.

References must use the same frame:

- A trajectory authored in the startup-heading local frame can be used directly in L.
- A world-frame trajectory must be transformed, including position, velocity, acceleration, jerk and its attitude or heading reference.
- Existing relative displacement trajectories aligned to the incoming world axes should be rotated by Q, without subtracting a world position a second time.
- World-referenced wind or other external vectors must follow the same convention.

For example, at a 90-degree startup heading, a world displacement (0,1,0) m is local displacement (1,0,0) m. Changing only the quaternion multiplication order leaves this translational mismatch unresolved.

An equally valid alternative is to retain the incoming orientation and world axes, translate the position origin only, and define all references in those axes. A desired heading relative to startup would then be \(\psi_d=\psi_0+\psi_{d,\mathrm{relative}}\). This is a useful diagnostic configuration, but simply deleting yaw correction while retaining a zero absolute yaw command changes the mission: it commands the aircraft toward world yaw zero.

Select the frame policy explicitly. Do not disable mocap or VIO merely to select the existing no-yaw-reset branch; those settings also control the localization pipeline.

## 4. Make acquisition and activation consistent

Current acquisition overwrites offsets on each callback, publishes zero position/velocity/rates, and freezes the latest offsets only after control time exceeds start_time (10 seconds in the checked-in JSON). The flight control state machine activates on its own time condition.

Recommended changes:

1. Separate valid-state acquisition, reference capture, and controller activation.
2. Capture a valid, stable reference deliberately before control activation. Record its timestamp, position, heading and frame identity.
3. Gate activation on reference readiness and fresh complete odometry, rather than elapsed time alone.
4. Publish measured rates and consistently transformed measurements; do not manufacture zero rates as a substitute for readiness.
5. Reset or initialize controller filters, integrators and reference states coherently at activation.
6. Validate finite data and quaternion norm before normalization. Monitor odometry freshness and estimator reset_counter. Use estimator-health criteria appropriate to the deployed PX4 version; do not assume the generic quality field is populated.
7. Define an explicit response to estimator resets during flight rather than silently continuing with stale offsets.
8. Replace independent per-component atomic reads/writes with a coherent snapshot. Individual atomics do not prevent the control thread from reading a position from one sample and quaternion components from different samples.

For a vehicle near a vertical attitude, an initial heading obtained from the horizontal body-forward projection is ill-conditioned. In that case define heading capture separately or inhibit capture until the chosen heading convention is meaningful; do not silently reset all attitude.

## 5. MRAC_GEOMETRIC: additional findings

### Rotational feedforward

The QUADM and QRBP implementations both contain:

~~~cpp
fft = inertia_matrix_q *
      (cim.omega.cross(inertia_matrix_q * cim.omega) - cim.alpha_d);
~~~

For rigid-body dynamics

\[
J\dot\omega+\omega\times(J\omega)=\tau,
\]

the gyroscopic compensation is \(\omega\times(J\omega)\), not \(J[\omega\times(J\omega)]\). The subtraction inside the present parentheses also combines a torque with an angular acceleration before multiplying by inertia.

At perfect tracking of an accelerating reference, with zero feedback/adaptive contribution, \(\omega=\omega_d\), and an exact derivative estimate, the transport term \(\omega\times\omega_d\) is zero and \(\alpha_d=\dot\omega_d\). Required torque is

\[
\tau=\omega\times(J\omega)+J\dot\omega_d.
\]

At zero rate and desired yaw acceleration +1 rad/s², the present expression gives a yaw torque of **−0.01061757 N·m**; the required value is **+0.01061757 N·m** with the checked-in QUADM inertia.

Re-derive the baseline and adaptive matching against the controller's proof. A baseline explicitly targeting the rate-reference derivative has the structural form

\[
\tau_{\rm base}
=\omega\times(J\omega)+J\left[
\dot\omega_{\rm ref}
-K_p\Xi_e-K_d(\omega-\omega_{\rm ref})\right],
\]

with any additional required terms dictated by that proof. Because the implementation distinguishes \(\omega_d\), \(\omega_{\rm ref}\), transported accelerations and filtered derivatives, a blind replacement of one sign is insufficient. Confirm which derivative the theorem requires, correct the cancellation, then audit the adaptation regressors and reference dynamics.

This is an independent implementation concern, particularly relevant to commanded yaw maneuvers. It is not proof that it caused a particular recorded flight failure.

### Large actual attitude errors

For a level desired attitude and pure yaw error \(\Delta\psi\), the implemented weighted attitude error gives

\[
\Xi_{e,z}=(a_1+a_2)\sin(\Delta\psi)=4.4\sin(\Delta\psi)
\]

with the checked-in weights. It has no small-angle approximation, but the restoring term weakens near 180° and vanishes exactly at 180°. Thus broad-domain attitude control must not be described as globally convergent on the strength of this smooth error alone.

For intentional large maneuvers, use feasible smooth heading/rate/acceleration references, test near-antipodal recovery, and consider a rigorously designed hybrid attitude strategy if recovery from all orientations is a requirement. Merely switching representation to quaternions does not remove this limitation or establish global stability.

The simple yaw-unwrapping state is assigned in this MRAC implementation, but the desired rotation construction uses sin/cos of psi_user. Euler wrap handling is therefore not the leading explanation for the shared initialization defect.

### Saturation and reference transitions

The controller clips individual motor thrusts after mixing. Large yaw demands can alter delivered roll, pitch and total thrust once limits are hit. Log both requested and realized wrench; assess allocation priorities and anti-windup/adaptation behavior against the applied command.

The shared trajectory generator starts with a stored yaw of zero, holds it at low horizontal speed, and switches to velocity-direction yaw above its threshold. That can create a heading transition at motion onset. Smooth or govern this transition with consistent rate and acceleration references.

These are candidate contributors to maneuver failures; the source review alone does not establish their occurrence in the students' flights.

## 6. Other controllers and QRBP

Every controller reading the affected shared state inherits YAW-01. The gyro/frame mismatch remains whether attitude feedback is Euler-, quaternion-, geometric-, or predictive-based.

QRBP MRAC_GEOMETRIC also computes body-frame velocity as \(R^{\rm T}v\), then uses it in aerodynamic calculations. The erroneous body-axis interpretation can therefore corrupt the aerodynamic angle and force calculations as well.

A separate issue in the Euler PID family is the desired-attitude construction. It rotates the requested world force with the complete CURRENT rotation \(R^{\rm T}\), then treats the result as absolute desired roll and pitch. A counterexample: if the aircraft is already pitched 20° and the requested thrust direction exactly matches that orientation, the code returns a desired pitch near 0°, instead of 20°.

For a prescribed desired Euler yaw, first rotate the force only by that desired yaw: \(f_h=R_z(-\psi_d)\mu\). On the intended nonsingular branch use \(T=\|\mu\|\), \(\phi_d=\arcsin(f_{h,y}/T)\), and \(\theta_d=\operatorname{atan2}(-f_{h,x},-f_{h,z})\). Alternatively construct a full desired rotation from thrust direction and a clearly defined heading convention. Include zero-thrust and degenerate-direction handling.

QUADM PID also directly multiplies Euler-angle acceleration feedback by body inertia. A full finite-angle inversion requires the Euler-rate/body-rate Jacobian and its derivative, or a body-rate/geometric design. Its existing formulation should not be assumed exact away from small tilt. These PID-family findings are separate from the MRAC_GEOMETRIC flight report.

## 7. Verification performed and required next

The supplied Python script checks the source expressions and gain fixtures against this exact checkout when --repo is provided. It reproduces the relevant equations independently using NumPy and SciPy; it does not execute the compiled C++ controller.

Completed:
- Six heading/roll counterexamples and proportional MRAC torque calculations using the checked-in gains/inertia.
- A combined roll/pitch/yaw acquisition inconsistency.
- 1,000 randomized checks of the proposed world-frame transformation: body velocity, gravity, body-rate kinematics and quaternion/matrix agreement. Maximum residual among these invariants was approximately 1.41e-15.
- A full-attitude-reset gravity counterexample.
- The geometric attitude error at yaw errors from 5° to 180°.
- A rotational feedforward sign counterexample.
- A PID force-inversion counterexample.
- All scripted assertions passed.

Recommended validation sequence:
1. Match the deployed source revision, platform, controller and sensor configuration to the reviewed code.
2. Exercise the real odometry callback with synthetic PX4 messages at initial headings 0°, ±30°, ±60°, ±90°, ±120° and 180°. Include combined roll/pitch and body rates.
3. Verify that the same physical roll or pitch produces the same correctly signed body correction at every initial heading. Verify the quaternion/Euler identity and \(\dot R=R\widehat\omega_B\).
4. Verify positions, velocities, trajectory derivatives, gravity and aerodynamic body velocities in the selected control frame. A useful invariant is \((QR)^{\rm T}(Qv)=R^{\rm T}v\).
5. Test missing/stale samples, nonunit/invalid quaternions, estimator resets, simultaneous activation and callback timing, and coherent sample handoff.
6. Run closed-loop SIL/HIL that includes the normal read_pix path. Separate initial-heading sweeps from commanded-yaw-error sweeps, including ±179° wrap crossings and near-180° attitude errors.
7. Recheck nominal MRAC rotational dynamics and feedforward with adaptation disabled for diagnosis, then verify the complete adaptive controller and saturating allocation.
8. Use a restrained, propeller-safe bench check of reported attitude, body rates and requested moments before controlled flight validation.

The checked-in global_config.hpp has SIMULATION_LOCKSTEP=1. flight_bridge.cpp:71–75 launches only the lockstep path in that build; lockstep_node.cpp:269–275 passes simulator states directly to the controller. Successful tests through that path alone do not test or clear the yaw-reset defect in read_pix.cpp.

Important sources for this distinction:
- [Build mode](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/include/config/global_config.hpp)
- [Flight bridge branch](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/flight_bridge/flight_bridge.cpp#L68)
- [Lockstep controller input](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/lockstep/lockstep_node.cpp#L269)

The immediate priority is the common frame correction and reference-ready handoff, followed by the MRAC feedforward correction and proof-consistency check. Gain retuning should follow these corrections, not substitute for them.

