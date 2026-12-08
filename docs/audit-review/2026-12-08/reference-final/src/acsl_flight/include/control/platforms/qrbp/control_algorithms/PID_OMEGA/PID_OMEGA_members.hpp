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
 * File:        PID_OMEGA_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        July 25, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: PID with angular velocities controller class members.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*
________/\\\__________/\\\\\\\\\______/\\\\\\\\\\\\\____/\\\\\\\\\\\\\___        
 _____/\\\\/\\\\_____/\\\///////\\\___\/\\\/////////\\\_\/\\\/////////\\\_       
  ___/\\\//\////\\\__\/\\\_____\/\\\___\/\\\_______\/\\\_\/\\\_______\/\\\_      
   __/\\\______\//\\\_\/\\\\\\\\\\\/____\/\\\\\\\\\\\\\\__\/\\\\\\\\\\\\\/__     
    _\//\\\______/\\\__\/\\\//////\\\____\/\\\/////////\\\_\/\\\/////////____    
     __\///\\\\/\\\\/___\/\\\____\//\\\___\/\\\_______\/\\\_\/\\\_____________   
      ____\////\\\//_____\/\\\_____\//\\\__\/\\\_______\/\\\_\/\\\_____________  
       _______\///\\\\\\__\/\\\______\//\\\_\/\\\\\\\\\\\\\/__\/\\\_____________ 
        _________\//////___\///________\///__\/////////////____\///______________
*/

#ifndef CONTROLLERS_PID_OMEGA_MEMBERS_HPP_
#define CONTROLLERS_PID_OMEGA_MEMBERS_HPP_

// YAW-04: runtime storage has defined values before the first sample or RK stage.
#include "controller_initialization.hpp"
#include "Eigen/Dense"
#include <chrono>
#include "qrbp.hpp"                   // Header file for vehicle specific information and some other functions
#include "aero_qrbp.hpp"              // Header file for aerodynamic specific information and some other functions

using namespace Eigen;
namespace _qrbp_{
namespace _pid_omega_{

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


// Structure for all the aerodynamic members of the controller
struct controller_internal_members_aero
{
  AeroStates states{};
  AeroCoeff coeff{};
  AeroDynamicMembers dyn{};
};

// Structure for the members that are mapped tot he rk4 vector after integration
struct controller_integrated_state_members
{
    // Translational Integral error
    Matrix<double, 3, 1> e_tran_pos_I = decltype(e_tran_pos_I)::Zero();

    // Integral error in Euler Angles
    Matrix<double, 3, 1> e_rot_eta_I = decltype(e_rot_eta_I)::Zero();

    // States for filter
    Matrix<double, 2, 1> state_roll_d_filter = decltype(state_roll_d_filter)::Zero();
    Matrix<double, 2, 1> state_pitch_d_filter = decltype(state_pitch_d_filter)::Zero();

    Matrix<double, 2, 1> state_omega_x_d_filter = decltype(state_omega_x_d_filter)::Zero();
    Matrix<double, 2, 1> state_omega_y_d_filter = decltype(state_omega_y_d_filter)::Zero();
    Matrix<double, 2, 1> state_omega_z_d_filter = decltype(state_omega_z_d_filter)::Zero();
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

    // Aerodynamic member variables
    controller_internal_members_aero aero{};

    // Rotation matrices
    Matrix<double, 3,3> R_I_J = decltype(R_I_J)::Identity();
    Matrix<double, 3,3> R_J_I = decltype(R_J_I)::Identity();
    Matrix<double, 3,3> R_W_J = decltype(R_W_J)::Identity();

    // Jacobian matrices
    Matrix<double, 3,3> Jacobian = decltype(Jacobian)::Zero();

    // Tranlational User Commands
    Matrix<double, 3, 1> r_user = decltype(r_user)::Zero();
    Matrix<double, 3, 1> r_dot_user = decltype(r_dot_user)::Zero();
    Matrix<double, 3, 1> r_ddot_user = decltype(r_ddot_user)::Zero();

    // Position in I
    Matrix<double, 3, 1> x_tran_pos = decltype(x_tran_pos)::Zero();

    // Translational velocities in I
    Matrix<double, 3, 1> x_tran_vel = decltype(x_tran_vel)::Zero();

    // Translational velocities in J - body frame
    Matrix<double, 3, 1> x_tran_vel_J = decltype(x_tran_vel_J)::Zero();

    // Translational error
    Matrix<double, 3, 1> e_tran_pos = decltype(e_tran_pos)::Zero();
    Matrix<double, 3, 1> e_tran_vel = decltype(e_tran_vel)::Zero();

    // Translational baseline control input
    Matrix<double, 3, 1> mu_tran_baseline = decltype(mu_tran_baseline)::Zero();

    // Total Translational control input
    Matrix<double, 3, 1> mu_tran_I = decltype(mu_tran_I)::Zero();

    // Translational control input in the body frame
    Matrix<double, 3, 1> mu_tran_J = decltype(mu_tran_J)::Zero();

    // Desired Euler Angles
    Matrix<double, 3, 1> eta_rot_d = decltype(eta_rot_d)::Zero();

    // Desired Euler Rates
    Matrix<double, 3, 1> eta_rot_rate_d = decltype(eta_rot_rate_d)::Zero();

    // Desired Angular Velocities
    Matrix<double, 3, 1> omega_rot_d = decltype(omega_rot_d)::Zero();

    // Desired Angular Acceleration
    Matrix<double, 3, 1> alpha_rot_d = decltype(alpha_rot_d)::Zero();

    // Internal States for filter
    Matrix<double, 2, 1> internal_state_roll_d_filter = decltype(internal_state_roll_d_filter)::Zero();
    Matrix<double, 2, 1> internal_state_pitch_d_filter = decltype(internal_state_pitch_d_filter)::Zero();

    Matrix<double, 2, 1> internal_state_omega_x_d_filter = decltype(internal_state_omega_x_d_filter)::Zero();
    Matrix<double, 2, 1> internal_state_omega_y_d_filter = decltype(internal_state_omega_y_d_filter)::Zero();
    Matrix<double, 2, 1> internal_state_omega_z_d_filter = decltype(internal_state_omega_z_d_filter)::Zero();

    // Euler Angles 
    Matrix<double, 3, 1> eta_rot = decltype(eta_rot)::Zero();

    // Quaternion
    Quaterniond q = decltype(q)::Identity();

    // Angular velocities 
    Matrix<double, 3, 1> omega_rot = decltype(omega_rot)::Zero();

    // Rotational Errors
    Matrix<double, 3, 1> e_rot_eta = decltype(e_rot_eta)::Zero();
    Matrix<double, 3, 1> e_rot_omega = decltype(e_rot_omega)::Zero();

    // Rotational baseline control input
    Matrix<double, 3, 1> tau_rot_baseline = decltype(tau_rot_baseline)::Zero();

    // Total rotational control input
    Matrix<double, 3, 1> tau_rot = decltype(tau_rot)::Zero();

    // Final Control input
    Matrix<double, 4, 1> u = decltype(u)::Zero();

    // Thrust
    Matrix<double, 4, 1> Thrust = decltype(Thrust)::Zero();

    // Thrust after Saturation
    Matrix<double, 4, 1> Sat_Thrust = decltype(Sat_Thrust)::Zero();
};

}   // namespace _pid_omega_
}   // namespace _qrbp_

#endif  // CONTROLLERS_PID_OMEGA_MEMBERS_HPP_
