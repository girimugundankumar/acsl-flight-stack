// SPDX-License-Identifier: BSD-3-Clause
#ifndef ACSL_ATTITUDE_COMMANDS_HPP_
#define ACSL_ATTITUDE_COMMANDS_HPP_

#include <Eigen/Dense>
#include <cmath>

namespace _attitude_commands_ {

// Q=R_d^T R maps current-body components to desired-frame components.
// For U(Q)=tr[G(I-Q)] and Q_dot=Q*hat(omega-R^T R_d Omega_d),
// U_dot = weightedAttitudeErrorBody(Q,weights).dot(omega-R^T R_d Omega_d).
// G is constant diagonal with positive weights. No 1/2 factor is used, matching
// the historical single-axis normalization. Inputs must be a valid rotation
// and finite weights. This smooth error retains principal-axis half turns.
inline Eigen::Vector3d weightedAttitudeErrorBody(const Eigen::Matrix3d& Q,
                                                const Eigen::Vector3d& weights) {
    const Eigen::Matrix3d GQ = weights.asDiagonal() * Q;
    const Eigen::Matrix3d skew_error = GQ - GQ.transpose();
    return {skew_error(2, 1), skew_error(0, 2), skew_error(1, 0)};
}

// All vectors are physical body components. The derivative is the ordinary
// component derivative of the SAME rate reference used in the feedback error.
inline Eigen::Vector3d bodyRateFeedforward(const Eigen::Matrix3d& inertia,
                                         const Eigen::Vector3d& omega,
                                         const Eigen::Vector3d& omega_ref_dot) {
    return omega.cross(inertia * omega) + inertia * omega_ref_dot;
}

struct EulerThrustCommand {
    double thrust;
    double roll;
    double pitch;
};

// Invert force = -T Rz(yaw_d) Ry(pitch_d) Rx(roll_d) e3 in gravity-aligned
// world/control coordinates. Measured attitude is deliberately not an input.
// Finite force/yaw inputs are required. This does not remove the Euler
// controller's pitch singularity or establish an admissible flight envelope.
inline EulerThrustCommand forceToEuler(const Eigen::Vector3d& force,
                                      double yaw_d,
                                      double previous_roll,
                                      double previous_pitch) {
    const double thrust = force.stableNorm();
    const double held_roll = std::isfinite(previous_roll) ? previous_roll : 0.;
    const double held_pitch = std::isfinite(previous_pitch) ? previous_pitch : 0.;
    // The force direction is undefined at zero thrust. Keep the previous tilt
    // instead of manufacturing an attitude jump or dividing by zero.
    if (thrust <= 1.e-9) return {thrust, held_roll, held_pitch};

    const Eigen::Vector3d direction = force / thrust;
    const double c = std::cos(yaw_d), s = std::sin(yaw_d);
    const double x = c * direction.x() + s * direction.y();
    const double y = -s * direction.x() + c * direction.y();
    const double z = direction.z();
    const double horizontal_pitch_plane = std::hypot(x, z);
    // atan2 avoids sqrt(1-r1*r1) becoming NaN from roundoff near |r1|=1.
    const double roll = std::atan2(y, horizontal_pitch_plane);
    // At pure lateral force, roll=+/-pi/2 and pitch is undetermined.
    const double pitch = horizontal_pitch_plane > 1.e-12
        ? std::atan2(-x, -z) : held_pitch;
    return {thrust, roll, pitch};
}

} // namespace _attitude_commands_
#endif
