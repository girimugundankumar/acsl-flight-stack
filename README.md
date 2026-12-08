# acsl-flight-stack
[![BSD License](https://img.shields.io/badge/License-BSD%203--Clause-blue.svg)](LICENSE)

Code developed for ACSL by Giri Mugundan Kumar for the purpose of running autonomous control systems using the PX4-Autopilot and ROS2.

To clone this repo with all the needed submodules you can run the command:

```bash
git clone --recurse-submodules https://github.com/girimugundankumar/acsl-flight-stack.git
```

To clone a specific brach from this repo with all the needed submodules you can run the command:

```bash
git clone -b <branch-name> --recurse-submodules https://github.com/girimugundankumar/acsl-flight-stack.git
```

## Introduction

The **acsl-flight-stack** is the development branch mainintained by Giri Mugundan Kumar for the official **[Advanced Control Systems Lab (ACSL) Flightstack - Winged](https://github.com/andrealaffly/ACSL-flightstack-winged)** release. It is a PX4-comaptible offboard flight stack for VTOL (vertical take-off and landing) UAVs (uncrewed aerial vehicles). The scope of this software is to support the UAV control community with a freeware, open-source solution that can serve as a shared platform and hence, facilitate comparison of research results.

We strongly encourage control practitioners, researchers, and UAV enthusiasts to:

- **Use this code**
- **Improve it**
- **Provide constructive feedback**
- **Propose edits through [GitHub](https://github.com/andrealaffly/ACSL_flightstack-aero.git)**

The stack supports quad-biplanes (QRBPs), which are quadcopters with two parallel wings, and includes a selectable medium quadcopter (QUADM) backstepping controller. This architecture currently supports up to 8 motors and, in the future, will be improved to support additional classes of fixed-wing aircraft.

## Outlook on the Control Architecture

QRBPs are inherently under-actuated. To manage this, the software includes:

- **Inner Loop**: Handles the rotational dynamics.
- **Outer Loop**: Manages the translational dynamics.

Both loops are governed by nonlinear equations of motion.

### Available Control Solutions

The QRBP inner and outer loops include two control designs:

1. **Continuous-Time Feedback-Linearizing Control Law** combined with a **PID (Proportional-Integral-Derivative) Control Law**.
2. The above control law is augmented by a **Model Reference Adaptive Control (MRAC) System**, incorporating an aerodynamic model. The aerodynamic lift and drag forces are deduced from experimental data points of a NACA0012 airfoil. 

For further details on these control architectures, refer to the following publications:

- M. Gramuglia, G. M. Kumar, and A. L'Afflitto, ["Two-Layer Adaptive Funnel MRAC with Applications to the Control of Multi-Rotor UAVs,"](https://doi.org/10.1109/RoMoCo60539.2024.10604361) *2024 13th International Workshop on Robot Motion and Control (RoMoCo),* Poznań, Poland, 2024, pp. 31-36.
- M. Gramuglia, G. M. Kumar, and A. L’Afflitto, ["A Hybrid Model Reference Adaptive Control System for Multi-Rotor Unmanned Aerial Vehicles,"](https://doi.org/10.2514/6.2024-0755) *AIAA SCITECH 2024 Forum, 2024.*
- J. A. Marshall, G. I. Carter, and A. L'Afflitto, ["Model Reference Adaptive Control for Prescribed Performance and Longitudinal Control of a Tail-Sitter UAV,"](https://arc.aiaa.org/doi/abs/10.2514/6.2022-1380) *AIAA SCITECH 2024 Forum, 2023.*
- E. Lavretsky and K. Wise, *"Robust and Adaptive Control: With Aerospace Applications,"*, London, UK: Springer, 2012.

Future versions of the software will include additional control systems.

## Hardware Requirements

This flight stack is compatible with **[ROS2 Galactic](https://docs.ros.org/en/galactic/Installation.html)** or **[Humble](https://docs.ros.org/en/humble/Installation.html)** and has been tested on an **[ODROID M1S](https://www.hardkernel.com/shop/odroid-m1s-with-8gbyte-ram-io-header/)** companion computer interfaced with a **[Pixhawk 6c](https://docs.px4.io/main/en/flight_controller/pixhawk6c.html)**. The companion computer runs **Ubuntu 20.04 Linux**. The firmware version of the flight controller is **[PX4 v1.15.0](https://docs.px4.io/v1.15/en/)**.

### Assumed UAV State

- Provided by a motion capture system over UDP (or, alternatively, GNSS).
- IMU (Inertial Measurement Unit) from the Pixhawk flight controller.

### QUADM adaptive backstepping

The QUADM uses an MRAC translational outer loop, geometric adaptive backstepping for body moments, and its own four-motor mixer. From the workspace root, select it for the ROS 2 `start` executable and run its two regression cases with

```bash
colcon build --packages-up-to acsl_flight --cmake-args -DACSL_QUADM_BACKSTEPPING=ON -DBUILD_TESTING=ON
colcon test --packages-select acsl_flight --ctest-args -R quadm_backstepping
colcon test-result --verbose
```

The default build selects QRBP MRAC_OBSERVER. Set `-DACSL_QUADM_BACKSTEPPING=OFF` to restore the normal selector in a build directory previously configured for QUADM. `BACKSTEPPING.use_constraint` in the QUADM gain file selects the ellipsoidal rate-error constraint. The shipped value is `true`. Both modes use the same body-frame virtual-rate derivative and nominal rigid-body torque. [QUADM gain file](src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json)

The nine adaptive features account for diagonal **inertia errors** in body axes and a matched linear body moment. The nominal tensor includes its known products of inertia. The port initializes the residual estimates at zero. Nonzero estimates from the original regressor require re-identification. The attitude logarithm uses the chart below a half-turn. Unknown products of inertia, command-filter fidelity, projected closed-loop guarantees and PX4 hardware validation remain open. [Source platform](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/8fabec381e4d7c99f294abab89f065e5fe0cb8ee/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC)

## Usage Instructions
To run the code you first need superuser control of your flight computer. Run:

If the installation is done as per the manual, run this first if not already run to start uxrce agent.
```bash
./utils/start_uxrce.sh
```

Then start the flightstack using:

```bash
cd utils
./start_flight.sh
```

> **Note:** If the script is not executable please make it executable by running 
> ```bash
> chmod +x setup_flight.sh
> ```



> **Note:** If the script is not executable please make it executable by running 
> ```bash
> chmod +x setup_uxrce.sh
> ```

## Maintenance Team

- [**Andrea L'Afflitto**](https://github.com/andrealaffly)
- [**Giri M. Kumar**](https://github.com/girimugundankumar)

For more information, visit [https://lafflitto.com](https://lafflitto.com).

[![ACSL Flight Stack Logo](https://lafflitto.com/images/ACSL_Logo.jpg)](https://lafflitto.com/ACSL.html)

---

This software is distributed under a permissive **3-Clause BSD License**.
