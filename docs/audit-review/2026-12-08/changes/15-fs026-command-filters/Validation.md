# FS-026 validation record

## Revisions and test boundary

| Role | Revision | Evidence |
| --- | --- | --- |
| Executed backstepping implementation | `f9e3fabe5387dbd4899353934097ec25c736a286` | The fork’s implementation branch and PR #6 head resolved to this commit. The harness compiles its controller, logger, polynomial trajectory and Lyapunov solver. [PR #6](https://github.com/girimugundankumar/acsl-flight-stack/pull/6) |
| Destination base | `807b4ec36055b924f6d6a0d0d360721eb1dd2269` | Giri’s `dev` at review time. Its QRBP implementations consume the fixed filters. [QRBP observer example](https://github.com/girimugundankumar/acsl-flight-stack/blob/807b4ec36055b924f6d6a0d0d360721eb1dd2269/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L605-L640) |
| Winged reference | `8fabec381e4d7c99f294abab89f065e5fe0cb8ee` | Immutable Git blobs for five geometric MRAC profiles, backstepping, and hybrid NMPC. The backstepping filter matrices match PR #6. [Reference code](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/8fabec381e4d7c99f294abab89f065e5fe0cb8ee) |
| Audit handoff base | `393e688cbdfd6f5ac7407beac60ff94d726cf38a` | Published PR #5 head used for this independent audit commit. Prior YAW-14 implementation is inspected through PR #6. [PR #5](https://github.com/girimugundankumar/acsl-flight-stack/pull/5) |

GCC 14.2.0, C++17, Boost 1.90, Python 3.12.16 and NumPy 2.3.5 were used on Linux. The Eigen and nlohmann/json submodules matched the PR’s gitlinks. A temporary gain file selects each backstepping mode. All numeric gains retain their shipped values. The tests exercise the compiled controller on a host. No PX4, aircraft, actuator model or live measurement stream participates.

## Startup and independent analytic fixtures

1. **Moving-reference activation.** On a fresh controller instance, use $x_r=0.2t$, $y_r=0.03t^2$, $z_r=-1$ with mission-relative time $t$. Start at the matching position and velocity with level attitude. At the first public `update()` / `run()`, the force norm was 12.64936379 N and the desired-frame rate norm was 0.299994389 rad/s. Both derivative filters returned zero. The source seeds the force states at the first force, then the angular states at the resulting desired-frame rate. This correctly initializes constant-input equilibria. A changing input can have a nonzero derivative at that instant. The startup guard latches a failed sample or run, and a new instance supplies the next mission’s initialization. [Run and seeding order](https://github.com/andrealaffly/acsl-flight-stack-Audit20261208/blob/f9e3fabe5387dbd4899353934097ec25c736a286/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L708-L750) · [Startup guard](https://github.com/andrealaffly/acsl-flight-stack-Audit20261208/blob/f9e3fabe5387dbd4899353934097ec25c736a286/src/acsl_flight/include/utils/control_algorithm_base/controller_initialization.hpp#L10-L59)
2. **Lateral force ramp.** Supply the exact settled state for a linear input to each production force-filter axis. For $\dot x=Ax+Bu$ and constant slope $v$, the particular solution is $x=-A^{-1}Bu-A^{-2}Bv$. Evaluate the production force-rate and triad functions at $\mu=(0,0,-10)$ N and $\dot\mu=(1,0,0)$ N/s. The controller reports 0.5 N/s laterally and −0.05 rad/s in pitch. Differentiating $R_y(-\arctan(t/10))$ gives −0.10 rad/s.
3. **Yaw-rate ramp.** Hold the force vertical and the vehicle level, with all rotational estimates and rates zero at the evaluation point. Initialize the yaw-rate filter on the settled unit-slope solution with instantaneous rate zero. Call the actual attitude and moment calculations. For $\psi=t^2/2$, the reference acceleration is +1 rad/s². The filter returned +0.1 rad/s² and the pre-mixer yaw moment was +0.001061757 N·m in both modes. The nominal moment for the reference acceleration is +0.01061757 N·m. This distinguishes the command-filter effect from the torque-sign correction in PR #6.

## Sampled replay

The input is a stationary hover reference with a prescribed lateral measurement $x=0.005\sin(\pi t)$ m and the corresponding measured velocity. Measured attitude is the identity, body rate is zero, and $z=-1$ m. Each tick goes through public `update()` and `run()` with the production RK4 model. The test reads the computed commands after the run through the controller's existing test friend. A fresh instance runs each step size. This is a measurement replay, so the two modes can give identical command-path results even though their inner-loop feedback differs.

Over $2\le t<6$ s, compute centered differences of consecutive output samples. Compare the reported matrix derivative with the centered difference of $R_d$ using the Frobenius norm. Compare the reported angular acceleration with the centered difference of the **reported desired-frame rate** using the Euclidean norm. Each relative RMS error equals the RMS of the discrepancy divided by the RMS of its own finite-difference reference. A phase-sensitive projection onto the 0.5 Hz excitation gives the pitch-component gains and phases below.

| Step | $\dot R_d$ error, RMS (s⁻¹) | $\dot R_d$ relative error | $\dot\Omega_d$ error, RMS (rad/s²) | $\dot\Omega_d$ relative error | Pitch rate gain and phase | Pitch acceleration gain and phase |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 10 ms | 0.136573 | 50.80% | 0.211968 | 89.86% | 0.5012, −9.44° | 0.1019, −4.84° |
| 5 ms | 0.135482 | 50.42% | 0.214582 | 89.97% | 0.5062, −8.79° | 0.1005, −3.89° |

The maximum ideal force residual $\|\mu+T R_de_3\|$ was $4.45\times10^{-16}$ N or less in all four replays. This checks command-vector consistency at the desired attitude. The replay does not measure force realized by an aircraft. The hybrid step calculation in the main review evaluates only the source filter and ideal-force mapping. [Full host output](evidence/host.txt) · [Coefficient and hybrid-step results](evidence/profiles.json)

## Reproduction

Use a checkout of the implementation at the PR #6 revision and a checkout of the winged repository containing the indicated reference commit. From the extracted review directory or from this stage in the audit tree, run the following commands. The C++ build requires an installed C++17 compiler and Boost.Log, Thread, and Filesystem. The profile script requires NumPy. The host runner uses a disposable build directory and gain profiles.

```sh
git -C /path/to/quadm-port submodule update --init src/acsl_flight/include/utils/eigen src/acsl_flight/include/utils/json
python3 tests/run_review.py /path/to/quadm-port
python3 tests/profiles.py /path/to/quadm-port /path/to/ACSL-flightstack-winged
```

For a custom Boost installation, add `--boost-prefix /path/to/prefix` to the host command. The recorded host results characterize the reviewed revision. An implementation that corrects the derivative relationships should replace the present characterization expectations with the chosen design's acceptance bounds.
