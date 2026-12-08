# YAW-04 — controller activation states

This correction concerns `andrealaffly/ACSL-flightstack-winged`. It builds on
the delivered FS-006 integration corrections. The source baseline, changed
paths, tests, and remaining validation are recorded in
[the change inventory](audits/YAW-04/Change-Inventory.md) and
[the validation record](audits/YAW-04/Validation.md).

## Operational sequence

Early Vicon/PX4 odometry acquisition and filtering are intentional. The vehicle
remains stationary in the cage while data settle. The normal node retains its
existing acquisition, reference-frame capture, readiness, and freshness checks.
Neither arming nor first control execution restarts those processes or
recaptures the position/heading origin.

The existing `FlightMainParams` entries in
`src/acsl_flight/params/flight_params/flight_main_params.json` remain configurable:

| Parameter | Current value | Meaning |
| --- | ---: | --- |
| `arm_time` | 5 s | Time to issue the arm request, subject to existing readiness checks |
| `start_time` | 10 s | Time to begin controller execution and the trajectory |

Both use elapsed time from the control node's steady mission clock. They are
not consecutive delays; `start_time - arm_time` is the armed waiting interval.
The activation validator requires `1 <= arm_time < start_time < end_time`.
An arm request is not an acknowledgement from PX4; acceptance validation
remains a separate deployment issue. These parameter values are unchanged.

In the current normal node, controller `update()` and `run()` are called only
in the Control phase. The preceding ten seconds settle the measurement path;
they do not integrate controller reference models or command differentiators.
YAW-04 initializes those controller states consistently at their first actual
calculation, using the latest accepted measurement. A caller that deliberately
runs a controller earlier retains its evolved states at later calls: there is
no time-triggered controller reset at arming or at ten seconds.

## Initial conditions and first command

| State or component | Initial condition / behavior |
| --- | --- |
| Runtime numerical storage | Explicit zero values; quaternions and rotation matrices use identity where appropriate |
| Outer reference model, where present | Measured position and velocity from the latest update before first `run()` |
| Legacy angular-rate reference, where present | Measured body angular velocity |
| Direct geometric MRAC | Existing measured-rate initialization and gain design retained |
| Error integrals, adaptive corrections, two-layer auxiliary error | Zero; no fictitious preflight error accumulation |
| Force command differentiators | Equilibrium for the actual initial force command |
| Geometric angular command differentiators | Equilibrium for their actual input, in that input's coordinates |
| Euler cascades | Seed angle differentiators, recompute desired rates, then seed acceleration filters |
| Hybrid NMPC force lowpass | Actual first outer optimizer/adaptive force, replacing the former fixed hover seed |
| Subsequent controller calls | Preserve integrated states, adaptive gains, filter history, and optimizer history |

For a held input to a filter,

$$
\dot{x}_f=A_f x_f+B_f u_0,\qquad
x_f(0)=-A_f^{-1}B_f u_0.
$$

The implementation solves this system and checks invertibility, finiteness,
and the equilibrium residual. It does not compute an explicit matrix inverse.
This prevents an artificial filter transient caused solely by an arbitrary
zero state. It does **not** suppress a real tracking error, force a zero
control torque, or guarantee a transient-free physical takeoff. The user yaw,
yaw rate, and explicit Euler yaw acceleration remain trajectory commands.

The backstepping angular filter input is expressed in the **desired frame**;
the geometric MRAC filter input is expressed in the **current body frame**.
Each receives its corresponding equilibrium. This does not resolve the
separate backstepping feedforward derivation (YAW-14) or command-filter scaling
and dynamic consistency questions (FS-026).

The packed integrator state is written in the same member order used by its
unpacking routine, with the existing exact-size check. Initialization occurs
outside RK stages. FS-006 stage recomputation and the separate direct-MRAC
integration remain intact.

## Lifetime and failure handling

One controller instance serves one mission. Repeated observation updates do
not integrate or emit control. First `run()` requires an accepted update;
the update checks finite measured values, a nonzero finite quaternion norm,
and nondecreasing mission time. These checks do not replace source packet
validation or the node's freshness checks.

A rejected sample, time reversal, or exception during an accepted update or control calculation latches
the controller fault. A new mission needs a new controller instance; the
normal node already uses a one-shot activation state machine, and the lockstep
interface already requires a process restart after a completed step sequence.
No new in-place reset or automatic rearming API is introduced.

The normal node catches controller exceptions, latches its existing Abort
state, and publishes no further control or heartbeat. Its existing PX4
offboard-loss behavior applies; the exception handler does not force an
airborne disarm. The lockstep callback returns `ok=false` and its default zero
motor response when controller execution throws. Neither path publishes a
partially initialized command.

This change adds no thrust-percentage enforcement, saturation compensation, or
actuator-feasibility gate. The agreed unsaturated control-design scope is
unchanged. Physical saturation avoidance remains the user's responsibility.

## Implementation coverage

| Platform | Current implementations |
| --- | --- |
| QRBP | MRAC_GEOMETRIC, MRAC_OBSERVER, MRAC_OMEGA, PID_OMEGA |
| QUADM | BACKSTEPPING_GEOMETRIC, MRAC_GEOMETRIC, MRAC_GEOMETRIC_2L, MRAC_GEOMETRIC_NA_EBCI, NMPC, NMPC_HYBRID, PID |
| X8 | MRAC_GEOMETRIC |

The five direct geometric MRAC implementations are also checked in their
legacy rotational mode. Historical QRBP PID/MRAC_PID implementations absent
from this source baseline are not claimed as repaired.
