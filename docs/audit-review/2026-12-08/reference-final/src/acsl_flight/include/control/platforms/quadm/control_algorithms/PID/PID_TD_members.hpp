/***********************************************************************************************************************
 * Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        PID_TD_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        July 10, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: PID controller class members.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*               _           _      _                      
 $$$$$$\  $$\   $$\  $$$$$$\  $$$$$$$\  $$\      $$\ 
$$  __$$\ $$ |  $$ |$$  __$$\ $$  __$$\ $$$\    $$$ |
$$ /  $$ |$$ |  $$ |$$ /  $$ |$$ |  $$ |$$$$\  $$$$ |
$$ |  $$ |$$ |  $$ |$$$$$$$$ |$$ |  $$ |$$\$$\$$ $$ |
$$ |  $$ |$$ |  $$ |$$  __$$ |$$ |  $$ |$$ \$$$  $$ |
$$ $$\$$ |$$ |  $$ |$$ |  $$ |$$ |  $$ |$$ |\$  /$$ |
\$$$$$$ / \$$$$$$  |$$ |  $$ |$$$$$$$  |$$ | \_/ $$ |
 \___$$$\  \______/ \__|  \__|\_______/ \__|     \__|
     \___|                                           
*/

#ifndef CONTROLLERS_PID_TD_MEMBERS_HPP_
#define CONTROLLERS_PID_TD_MEMBERS_HPP_

// YAW-04: runtime storage has defined values before the first sample or RK stage.
#include "controller_initialization.hpp"
#include "Eigen/Dense"
#include <chrono>
#include "quadm.hpp"           // Header file for vehicle specific information and some other functions

using namespace Eigen;
namespace _quadm_{
namespace _pid_{

// Structure for all parameter members of the controller
struct controller_internal_parameters
{
  // Proportional Gains for translational
  Matrix<double, 3, 3> Kp_tran;

  // Integral Gains for translational
  Matrix<double, 3, 3> Ki_tran;

  // Differential Gains for translational
  Matrix<double, 3, 3> Kd_tran;

  // Proportional Gains for rotational
  Matrix<double, 3, 3> Kp_rot;

  // Integral Gains for rotational
  Matrix<double, 3, 3> Ki_rot;

  // Differential Gains for rotational
  Matrix<double, 3, 3> Kd_rot;

};


// Structure for the members that are mapped to the rk4 vector after integration
struct controller_integrated_state_members
{
  // Translational Integral error
  Matrix<double, 3, 1> e_tran_pos_I = decltype(e_tran_pos_I)::Zero();

  // States for filter
  Matrix<double, 2, 1> state_roll_d_filter = decltype(state_roll_d_filter)::Zero();
  Matrix<double, 2, 1> state_pitch_d_filter = decltype(state_pitch_d_filter)::Zero();

  Matrix<double, 2, 1> state_roll_dot_d_filter = decltype(state_roll_dot_d_filter)::Zero();
  Matrix<double, 2, 1> state_pitch_dot_d_filter = decltype(state_pitch_dot_d_filter)::Zero();

  // Integral error in Euler angles
  Matrix<double, 3, 1> e_eta_I = decltype(e_eta_I)::Zero();

};

// Structure for the internal members of the controller
struct controller_internal_members
{
  // Time
  double t{};

  // Control execution duration
  double alg_duration{};
  std::chrono::high_resolution_clock::time_point alg_start_time{};
  std::chrono::high_resolution_clock::time_point alg_end_time{};

  // Rotation matrices
  Matrix<double, 3,3> R_J_I = decltype(R_J_I)::Identity();
  Matrix<double, 3,3> R_I_J = decltype(R_I_J)::Identity();
  Matrix<double, 3,3> R_W_J = decltype(R_W_J)::Identity();

  // Jacobian matrices
  Matrix<double, 3,3> Jacobian = decltype(Jacobian)::Zero();
  Matrix<double, 3,3> Jacobian_inv = decltype(Jacobian_inv)::Zero();
  
  // Translational User Commands
  Matrix<double, 3, 1> r_user = decltype(r_user)::Zero();
  Matrix<double, 3, 1> r_dot_user = decltype(r_dot_user)::Zero();
  Matrix<double, 3, 1> r_ddot_user = decltype(r_ddot_user)::Zero();

  // Quaternion
  Quaterniond q = decltype(q)::Identity();

  // Position in I
  Matrix<double, 3, 1> x_tran_pos = decltype(x_tran_pos)::Zero();

  // Velocity in I
  Matrix<double, 3, 1> x_tran_vel = decltype(x_tran_vel)::Zero();

  // Translational velocities in J
  Matrix<double, 3,1> x_tran_vel_J = decltype(x_tran_vel_J)::Zero();

  // Translational error
  Matrix<double, 3, 1> e_tran_pos = decltype(e_tran_pos)::Zero();
  Matrix<double, 3, 1> e_tran_vel = decltype(e_tran_vel)::Zero();

  // Translational baseline control input 
  Matrix<double, 3, 1> mu_tran_baseline = decltype(mu_tran_baseline)::Zero();

  // Translational control input in the inertial frame
  Matrix<double, 3, 1> mu_tran_I = decltype(mu_tran_I)::Zero();

  // Translational control input in the body frame
  Matrix<double, 3, 1> mu_tran_J = decltype(mu_tran_J)::Zero();

  // Desired Euler Angles
  Matrix<double, 3, 1> eta_rot_d = decltype(eta_rot_d)::Zero();

  // Desired Euler Rates
  Matrix<double, 3, 1> eta_rot_rate_d = decltype(eta_rot_rate_d)::Zero();

  // Desired Euler Acceleration
  Matrix<double, 3, 1> eta_rot_acceleration_d = decltype(eta_rot_acceleration_d)::Zero();

  // Internal States for filter
  Matrix<double, 2, 1> internal_state_roll_d_filter = decltype(internal_state_roll_d_filter)::Zero();
  Matrix<double, 2, 1> internal_state_pitch_d_filter = decltype(internal_state_pitch_d_filter)::Zero();

  Matrix<double, 2, 1> internal_state_roll_dot_d_filter = decltype(internal_state_roll_dot_d_filter)::Zero();
  Matrix<double, 2, 1> internal_state_pitch_dot_d_filter = decltype(internal_state_pitch_dot_d_filter)::Zero();
  
  // Euler Angles
  Matrix<double, 3, 1> eta_rot = decltype(eta_rot)::Zero();

  // Angular rates
  Matrix<double, 3, 1> eta_rot_rate = decltype(eta_rot_rate)::Zero();

  // Angular velocities
  Matrix<double, 3, 1> omega_rot = decltype(omega_rot)::Zero();

  // Error in Euler angles and rates
  Matrix<double, 3, 1> e_eta = decltype(e_eta)::Zero();
  Matrix<double, 3, 1> e_eta_rate = decltype(e_eta_rate)::Zero();

  // Rotational Baseline control input
  Matrix<double, 3, 1> tau_rot_baseline = decltype(tau_rot_baseline)::Zero();

  // Rotational control input
  Matrix<double, 3, 1> tau_rot = decltype(tau_rot)::Zero();
  
  // Final Control Input
  Matrix<double, 4, 1> u = decltype(u)::Zero();

  // Thrust 
  Matrix<double, 4,1> Thrust = decltype(Thrust)::Zero();

  // Thrust after Saturation
  Matrix<double, 4,1> Sat_Thrust = decltype(Sat_Thrust)::Zero();

};

} // namespace _pid_
} // namespace _quadm_

#endif // CONTROLLERS_PID_TD_MEMBERS_HPP_
