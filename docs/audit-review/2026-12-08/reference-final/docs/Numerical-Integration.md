# Controller-state numerical integration

Scope: `andrealaffly/ACSL-flightstack-winged`, FS-006 correction on the delivered
diagonal direct-MRAC baseline from source `8fabec381e4d7c99f294abab89f065e5fe0cb8ee`.

## Sampled implementation contract

At a control tick, `update()` acquires the measured state and reference sample.
`run(h)` computes the command at that tick, then advances the controller states
over the interval of length `h`. Measurements, user-reference samples, sample
time, aerodynamic data and predictive baseline commands are held during this
interval. Trial RK evaluations recompute algebraic quantities that depend on
integrated states. They do not predict additional vehicle measurements or query
future trajectory points.

For held inputs `u_k`, the callback evaluates `f(z_stage, u_k)`. Previously it
returned `f(z_k, u_k)` at every stage, reducing the state-dependent runtime
integration to a forward-Euler increment despite the RK stepper name.

The callback now:

1. Saves working and integrated-member storage with exception-safe restoration.
2. Unpacks the stepper-supplied stage state, without modifying its array.
3. Recomputes continuous reference, filter, integral and adaptive derivatives in
   dependency order, including stage-dependent projection and leakage terms.
4. Packs all derivative entries and verifies the exact state dimension.
5. Restores working storage, leaving only the derivative array as the result.

The stepper commits its final array once. The existing next-`update()` unpacking
contract is retained: the command and working diagnostics describe the tick's
left endpoint, while the packed state has advanced to the next endpoint. A
complete replay schema remains a separate logging task.

## Coverage

| Platform | Controller | Integration |
|---|---|---|
| QRBP | MRAC_GEOMETRIC | Stage-dependent RK4; direct rotational helper remains separate |
| QRBP | MRAC_OBSERVER | Stage-dependent Cash–Karp 5(4), fixed step |
| QRBP | MRAC_OMEGA | Stage-dependent Cash–Karp 5(4), fixed step |
| QRBP | PID_OMEGA | Stage-dependent RK4 |
| QUADM | BACKSTEPPING_GEOMETRIC | Stage-dependent RK4 |
| QUADM | MRAC_GEOMETRIC | Stage-dependent RK4; direct rotational helper remains separate |
| QUADM | MRAC_GEOMETRIC_2L | Stage-dependent RK4, including auxiliary/gain states; direct rotational helper separate |
| QUADM | MRAC_GEOMETRIC_NA_EBCI | Stage-dependent RK4; direct rotational helper separate |
| QUADM | NMPC | Held position-error integral; state-independent RHS |
| QUADM | NMPC_HYBRID | Stage-dependent RK4 with held optimizer outputs |
| QUADM | PID | Stage-dependent RK4; current-stage cascaded-filter ordering |
| X8 | MRAC_GEOMETRIC | Stage-dependent RK4; direct rotational helper separate |

QRBP PID and MRAC_PID from the older Batch 7 audit are absent from this base.
They are not additional implemented or tested paths in this correction.

## Events and side effects

Hybrid reset decisions, optimizer solves, warm-start shifts, command allocation,
publication and logging remain tick operations. They are not repeated during
trial stages. The optional sine-test diagnostic is emitted once per tick;
its existing measurement-substitution behavior remains the separate FS-037 issue.

The five direct-MRAC helpers already evaluate their own RK4 stage states and
advance once per tick with their original held input. The surrounding callback
does not call the direct rotational command method at trial stages, overwrite
that held input, or integrate the disabled legacy rotational slots. This preserves
the existing partitioned sampled architecture. It is not a claim of fourth-order
integration of a continuously coupled plant/controller/reference system.

Standalone NMPC only integrates the measured position error held for the tick.
Its derivative is independent of the integral state; `z_next = z + h*error` is
the exact update for that held-input problem and is not the cached-state defect.

QUADM PID's acceleration filters previously used retained desired rates. Their
forcing now uses the first filter's output evaluated from the same RK stage.

## Validation and limits

Run from the repository root (Boost headers must be installed or provided):

```bash
python3 src/acsl_flight/test/run_integration_tests.py
python3 src/acsl_flight/test/run_yaw_controller_tests.py
```

Both runners accept `--boost-include /path/containing/boost` and
`--trajectory-mode normal` or `lockstep`. The integration runner also accepts
`--only <path-substring>` and `--sanitize` (undefined-behavior sanitizer).
It uses the actual controller sources and math, temporarily exposes private
members for tests, and replaces the logging backend with no-ops. It runs the
five geometric implementations in both direct and legacy rotational modes.
Temporary test gain copies supply a 10% **inertia** uncertainty declaration;
flight gain files and global platform/controller selection remain unchanged.

Checks cover trial-state dependence, stale derivative poisoning, repeatability,
restoration of committed state/output, analytic filter convergence, constant-RHS
NMPC integration, invalid steps and repeated actual update/run calls. An injected
cached-RHS negative control is available with `--negative-cache`; select a
state-dependent controller and expect a failed regression.

Observed analytic order in a smooth filter subsystem validates its numerical
integration, not closed-loop stability. Projection boundaries and other nonsmooth
branches can reduce convergence order. The existing Cash–Karp call is fixed-step;
it does not provide adaptive error-controlled timestep selection.

Stage recomputation and working-state snapshots increase runtime and stack use.
Production ROS/PX4 builds, target timing/stack measurements, actual middleware
concurrency, SIL/HIL and flight remain required evidence. Controller initialization,
filter scale, discrete parameter bounds, sampled stability, geometric backstepping
matching and large-error attitude recovery remain their separately tracked tasks.

No thrust percentage, actuator-limit enforcement or saturation compensation is
introduced. Control analysis retains the agreed unsaturated-actuation assumption.
