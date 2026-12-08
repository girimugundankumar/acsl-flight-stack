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
 * File:        BACKSTEPPING_GEOMETRIC_TD.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Adaptive backstepping on SO(3) (inner loop) with MRAC outer loop for the medium quadrotor. Inherts the
 *              class controller_base for the basic functionality that
 *              is to be used for all control algorithms.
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

#include "BACKSTEPPING_GEOMETRIC_TD.hpp"
#include "integration_stage.hpp"
#include "signed_adaptive_update.hpp"

namespace _quadm_{
namespace _backstepping_geometric_{

// SO(3) helpers used by the adaptive backstepping inner loop
namespace
{

Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
    Eigen::Matrix3d S;
    S << 0.0, -v(2), v(1),
         v(2), 0.0, -v(0),
        -v(1), v(0), 0.0;
    return S;
}

Eigen::Vector3d vee(const Eigen::Matrix3d& S)
{
    return Eigen::Vector3d(S(2, 1), S(0, 2), S(1, 0));
}

Eigen::Vector3d so3LogVee(const Eigen::Matrix3d& R)
{
    const double c = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
    const double theta = std::acos(c);

    if (theta < 1e-8) {
        return vee(0.5 * (R - R.transpose()));
    }

    return (theta / (2.0 * std::sin(theta))) * vee(R - R.transpose());
}

// Qdot = Q * skew(relative_body_rate), so Log(Q) uses the right Jacobian.
Eigen::Matrix3d so3RightJacobianInverse(const Eigen::Vector3d& phi)
{
    const double theta_squared = phi.squaredNorm();
    const Eigen::Matrix3d S = skew(phi);
    double quadratic;
    if (theta_squared < 1e-6) {
        quadratic = 1.0 / 12.0 + theta_squared / 720.0;
    } else {
        const double half_theta = 0.5 * std::sqrt(theta_squared);
        quadratic = (1.0 - half_theta / std::tan(half_theta)) / theta_squared;
    }
    return Eigen::Matrix3d::Identity() + 0.5 * S + quadratic * S * S;
}

} // namespace

// Concstructor - Take care to initilaize the logger
backstepping_geometric::backstepping_geometric(flight_params* p, const std::string & controller_log_dir_) :
						                   controller_base(p), ud(p), logger(&cim, &csm, &cip, &control_input, controller_log_dir_) {

	// Reading in the paramters
	read_params("./src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json");

	// Initial Conditions
	init();

}

// Destructor
backstepping_geometric::~backstepping_geometric() {
	// Destructor implementation
}

// Incrementally unwrap yaw by removing ±2*pi jumps in the difference.
double backstepping_geometric::unwrapPsiSimple(double psi_wrapped, ::_quadm_::_backstepping_geometric_::SimplePsiUnwrapState &state)
{
    constexpr double pi    = M_PI;
    constexpr double twoPi = 2.0 * M_PI;

    // First sample: just pass through
    if (!state.initialized) {
        state.prevUnwrapped = psi_wrapped;
        state.initialized   = true;
        return psi_wrapped;
    }

    double dp = psi_wrapped - state.prevUnwrapped;

    // Bring the increment into [-pi, pi]
    if (dp > pi) {
        dp -= twoPi;
    } else if (dp < -pi) {
        dp += twoPi;
    }

    double psi_unwrapped = state.prevUnwrapped + dp;
    state.prevUnwrapped  = psi_unwrapped;
    return psi_unwrapped;
}

// Implementing virtual functions from controller_base
void backstepping_geometric::read_params(const std::string& jsonFile) {

	// Create the file stream
	std::ifstream file(jsonFile);
	nlohmann::json j;
	file >> j;

  // Controller matrices ----------------------------------------------------------------------------------------------
  // Translational parameters
  cip.Kp_refmod_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KP_refmod_translational"]);
  cip.Ki_refmod_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KI_refmod_translational"]);
  cip.Kd_refmod_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KD_refmod_translational"]);
  cip.Kp_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KP_translational"]);
  cip.Ki_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KI_translational"]);
  cip.Kd_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KD_translational"]);
  cip.Gamma_x_tran = jsonToScaledMatrix<double, 6, 6>(j["TRANSLATIONAL"]["Gamma_x_translational"]);
  cip.Gamma_r_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["Gamma_r_translational"]);
  cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 6, 6>(j["TRANSLATIONAL"]["Gamma_Theta_translational"]);
  cip.Q_tran = jsonToScaledMatrix<double, 6, 6>(j["TRANSLATIONAL"]["Q_translational"]);

  // Rotational parameters
  cip.Kp_att = jsonToScaledMatrix<double, 3, 3>(j["ROTATIONAL"]["KP_rotational"]);
  cip.Kd_att = jsonToScaledMatrix<double, 3, 3>(j["ROTATIONAL"]["KD_rotational"]);

  // Differentiator matrices
  cip.A_filter_mu = jsonToScaledMatrix<double, 2, 2>(j["FILTERS"]["A_filter_mu"]);
  cip.B_filter_mu = jsonToScaledMatrix<double, 2, 1>(j["FILTERS"]["B_filter_mu"]);
  cip.C_filter_mu = jsonToScaledMatrix<double, 1, 2>(j["FILTERS"]["C_filter_mu"]);
  cip.A_filter_omega_d = jsonToScaledMatrix<double, 2, 2>(j["FILTERS"]["A_filter_omega_d"]);
  cip.B_filter_omega_d = jsonToScaledMatrix<double, 2, 1>(j["FILTERS"]["B_filter_omega_d"]);
  cip.C_filter_omega_d = jsonToScaledMatrix<double, 1, 2>(j["FILTERS"]["C_filter_omega_d"]);

  // Robustification Parameters
  cip.dead_zone_delta_translational = j["ROBUSTIFICATION"]["dead_zone_delta_translational"];
  cip.dead_zone_e0_translational = j["ROBUSTIFICATION"]["dead_zone_e0_translational"];
  cip.sigma_x_translational = j["ROBUSTIFICATION"]["sigma_x_translational"];
  cip.sigma_r_translational = j["ROBUSTIFICATION"]["sigma_r_translational"];
  cip.sigma_Theta_translational = j["ROBUSTIFICATION"]["sigma_Theta_translational"];
  cip.projection_x_max_x_translational = j["ROBUSTIFICATION"]["projection_x_max_x_translational"];
  cip.projection_epsilon_x_translational = j["ROBUSTIFICATION"]["projection_epsilon_x_translational"];
  cip.projection_x_max_r_translational = j["ROBUSTIFICATION"]["projection_x_max_r_translational"];
  cip.projection_epsilon_r_translational = j["ROBUSTIFICATION"]["projection_epsilon_r_translational"];
  cip.projection_x_max_Theta_translational = j["ROBUSTIFICATION"]["projection_x_max_Theta_translational"];
  cip.projection_epsilon_Theta_translational = j["ROBUSTIFICATION"]["projection_epsilon_Theta_translational"];

  cip.projection_x_max_Theta_rotational = j["ROBUSTIFICATION"]["projection_x_max_Theta_rotational"];
  cip.projection_epsilon_Theta_rotational = j["ROBUSTIFICATION"]["projection_epsilon_Theta_rotational"];

  // Adaptive backstepping parameters
  cip.K_backstepping = jsonToScaledMatrix<double, 3, 3>(j["BACKSTEPPING"]["K"]);
  cip.kappa_backstepping = j["BACKSTEPPING"]["kappa"];
  cip.Gamma_adap = jsonToScaledMatrix<double, 9, 9>(j["BACKSTEPPING"]["Gamma_adap"]);
  cip.use_constraint = j["BACKSTEPPING"]["use_constraint"];
  cip.robust_mu = j["BACKSTEPPING"]["robust_mu"];
  cip.s_max = j["BACKSTEPPING"]["s_max"];
  cip.M_constraint = jsonToScaledMatrix<double, 3, 3>(j["BACKSTEPPING"]["M_constraint"]);

  if (cip.robust_mu < 0.0) {
    throw std::invalid_argument("BACKSTEPPING.robust_mu must be nonnegative.");
  }
  if (cip.projection_x_max_Theta_rotational < 0.0
      || cip.projection_epsilon_Theta_rotational <= 0.0) {
    throw std::invalid_argument(
        "The rotational robust projection requires x_max >= 0 and epsilon > 0.");
  }
  if (cip.use_constraint) {
    if (cip.s_max <= 0.0
        || !cip.M_constraint.isDiagonal()
        || (cip.M_constraint.diagonal().array() <= 0.0).any()) {
      throw std::invalid_argument(
          "The backstepping constraint requires s_max > 0 and diagonal M > 0.");
    }
  }

}

// Implementing virtual functions from controller_base
void backstepping_geometric::init() {

  // Set the inital conditions
  y.fill(0.0);
  dy.fill(0.0);

  /// Translational - Initialize matrices
  // Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
  initMat(cip.B_tran);
  cip.B_tran.block<3, 3>(3, 0) = Matrix3d::Identity();

  // Initialize to zero the 6x6 matrix
  initMat(cip.A_ref_tran);
  // Set the top-right 3x3 block as follows
  cip.A_ref_tran.block<3, 3>(0, 3) = Matrix3d::Identity();
  // Set the bottom-left 3x3 block as follows
  cip.A_ref_tran.block<3, 3>(3, 0) = -cip.Kp_refmod_tran;
  // Set the bottom-right 3x3 block as follows
  cip.A_ref_tran.block<3, 3>(3, 3) = -cip.Kd_refmod_tran;

  // Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
  initMat(cip.B_ref_tran);
  cip.B_ref_tran.block<3, 3>(3, 0) = (1.0 / MASS) * Matrix3d::Identity();

  // Solve the continuous Lyapunov equation to compute P_translational
  cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);

}

// Function to update all the states
void backstepping_geometric::update(double time,
                            double x,
                            double y,
                            double z,
                            double vx,
                            double vy,
                            double vz,
                            double q0,
                            double q1,
                            double q2,
                            double q3,
                            double roll,
                            double pitch,
                            double yaw,
                            double w_x,
                            double w_y,
                            double w_z)
{
  // YAW-04: validate before mutating measured states or yaw-unwrapping history.
  startup_.observe(time, {x,y,z,vx,vy,vz,roll,pitch,yaw,w_x,w_y,w_z}, q0,q1,q2,q3);


  // 1. Assign all the states ----------------------------------------------------
  cim.t = time;

  // Assign the Translational States
  cim.x_tran_pos << x,y,z;
  cim.x_tran_vel << vx, vy, vz;
  cim.x_tran << cim.x_tran_pos,
                cim.x_tran_vel;

  // Assign the quaternions and ensure it is normalized
  // q0 = w, q1 = x, q2 = y, q3 = z
  cim.q = Quaterniond(q0, q1, q2, q3).normalized();

  // Assign the rotation matrices
  cim.Rji = cim.q.toRotationMatrix(); // rotation from the body to the inertial frame
  cim.Rij = cim.Rji.transpose();      // rotation from the inertial to the body frame

  // Asign the angular velocity
  cim.omega << w_x, w_y, w_z;

  // 2. Get the reference trajectory ---------------------------------------------
  ud.updateUserDefinedTrajectory(time);
  cim.r_user = ud.getUserDefinedPosition();
  cim.r_dot_user = ud.getUserDefinedVelocity();
  cim.r_ddot_user = ud.getUserDefinedAcceleration();
  cim.psi_user = ud.getUserDefinedYaw();
  cim.psi_user_unwrapped = unwrapPsiSimple(cim.psi_user, this->psiState);
  cim.psi_dot_user = ud.getUserDefinedYawRate();

  // 3. Capture the time before the execution of the controller ------------------
  cim.alg_start_time = std::chrono::high_resolution_clock::now();

  // 4. Assign the values from the integrator ------------------------------------
  assign_from_rk4();

  startup_.finishUpdate();
}

// YAW-04: commit startup values in exactly the same order as unpacking.
void backstepping_geometric::pack_integrated_state()
{
  int index = 0;
  assignElementsToDxdt(csm.state_mu_x_filter, y, index);
  assignElementsToDxdt(csm.state_mu_y_filter, y, index);
  assignElementsToDxdt(csm.state_mu_z_filter, y, index);
  assignElementsToDxdt(csm.state_omega_x_d_filter, y, index);
  assignElementsToDxdt(csm.state_omega_y_d_filter, y, index);
  assignElementsToDxdt(csm.state_omega_z_d_filter, y, index);
  assignElementsToDxdt(csm.e_tran_pos_I, y, index);
  assignElementsToDxdt(csm.e_tran_pos_ref_I, y, index);
  assignElementsToDxdt(csm.x_tran_ref, y, index);
  assignElementsToDxdt(csm.K_hat_x_tran, y, index);
  assignElementsToDxdt(csm.K_hat_r_tran, y, index);
  assignElementsToDxdt(csm.Theta_hat_tran, y, index);
  assignElementsToDxdt(csm.Theta_hat_rot, y, index);
  _integration_stage_::checkPackedSize(index, y.size());
}

void backstepping_geometric::assign_from_rk4()
{
  assign_from_rk4(y);
}

void backstepping_geometric::assign_from_rk4(const IntegratedState& state)
{
  int index = 0;

  //------------ assign after integration  ------------//
  assignElementsToMembers(csm.state_mu_x_filter, state, index);
  assignElementsToMembers(csm.state_mu_y_filter, state, index);
  assignElementsToMembers(csm.state_mu_z_filter, state, index);
  assignElementsToMembers(csm.state_omega_x_d_filter, state, index);
  assignElementsToMembers(csm.state_omega_y_d_filter, state, index);
  assignElementsToMembers(csm.state_omega_z_d_filter, state, index);

  assignElementsToMembers(csm.e_tran_pos_I, state, index);
  assignElementsToMembers(csm.e_tran_pos_ref_I, state, index);
  assignElementsToMembers(csm.x_tran_ref, state, index);
  assignElementsToMembers(csm.K_hat_x_tran, state, index);
  assignElementsToMembers(csm.K_hat_r_tran, state, index);
  assignElementsToMembers(csm.Theta_hat_tran, state, index);

  assignElementsToMembers(csm.Theta_hat_rot, state, index);

  _integration_stage_::checkPackedSize(index, state.size());
}


// Model function for integration
void backstepping_geometric::model(const IntegratedState &y, IntegratedState &dy, [[maybe_unused]] const double t)
{
  // Inputs and sample time are held for this controller tick.
  // Only the integrated state varies between RK stages.
  (void)t;
  _integration_stage_::ScopedRestore restore_csm(csm);
  _integration_stage_::ScopedRestore restore_cim(cim);
  assign_from_rk4(y);
  compute_translational_control_in_I();
  compute_translational_control_rate();
  compute_u1_R_d();
  compute_rotational_control();
  dy.fill(0.0);

  int index = 0;

  //------------ Fill up the dy for integration  ------------//
  assignElementsToDxdt(cim.internal_state_mu_x_filter, dy, index);
  assignElementsToDxdt(cim.internal_state_mu_y_filter, dy, index);
  assignElementsToDxdt(cim.internal_state_mu_z_filter, dy, index);
  assignElementsToDxdt(cim.internal_state_omega_x_d_filter, dy, index);
  assignElementsToDxdt(cim.internal_state_omega_y_d_filter, dy, index);
  assignElementsToDxdt(cim.internal_state_omega_z_d_filter, dy, index);

  assignElementsToDxdt(cim.e_tran_pos, dy, index);
  assignElementsToDxdt(cim.e_tran_pos_ref, dy, index);
  assignElementsToDxdt(cim.x_tran_ref_dot, dy, index);
  assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);
  assignElementsToDxdt(cim.K_hat_r_tran_dot, dy, index);
  assignElementsToDxdt(cim.Theta_hat_tran_dot, dy, index);

  assignElementsToDxdt(cim.Theta_hat_rot_dot, dy, index);


  _integration_stage_::checkPackedSize(index, dy.size());
}

// Function to compute the outerloop control in I
void backstepping_geometric::compute_translational_control_in_I()
{

  // Compute the error in the states
  cim.e_tran_pos << cim.x_tran_pos - csm.x_tran_ref.head<3>();
  cim.e_tran_vel << cim.x_tran_vel - csm.x_tran_ref.tail<3>();
  cim.e_tran << cim.e_tran_pos,
                cim.e_tran_vel;

  // Compute the translational position error between the reference model and the user defined trajectory
  cim.e_tran_pos_ref << csm.x_tran_ref.head<3>() - cim.r_user;

  // Compute the refernce command input [reference model - user_defined_trajectory]
  cim.r_cmd_tran << MASS * ( - cip.Ki_refmod_tran * csm.e_tran_pos_ref_I      // Integral term
                              + cip.Kp_refmod_tran * cim.r_user                // Proportional term
                              + cip.Kd_refmod_tran * cim.r_dot_user            // Derivative term
                              + cim.r_ddot_user );                             // Feedforward term

  // Reference model
  cim.x_tran_ref_dot << cip.A_ref_tran * csm.x_tran_ref
                      + cip.B_ref_tran * cim.r_cmd_tran;

  // Compute the baseline control input
  cim.mu_tran_baseline << MASS*( - cip.Kp_tran * cim.e_tran_pos               // Proportional term
                                  - cip.Kd_tran * cim.e_tran_vel               // Derivative term
                                  - cip.Ki_tran * csm.e_tran_pos_I             // Integral term
                                  + cim.x_tran_ref_dot.tail<3>() )             // Feedforward term
                                  - MASS * G * e3_basis;                       // Weight Dynamic inversion term

  // Outer loop regressor (aerodynamic drag term)
  // Compute velocity in body frame J: v_J = R_ij * v_I
  Matrix<double, 3, 1> v_J = cim.Rij * cim.x_tran_vel;
  double v_J_norm = v_J.norm();
  cim.outer_loop_regressor << -0.5 * v_J * v_J_norm;

  // Compute the augmented regressor vector
  cim.augmented_outer_loop_regressor << cim.mu_tran_baseline,
                    cim.outer_loop_regressor;

  // Cache the transpose of the tracking error * P * B
  Matrix<double, 1, 3> e_transpose_p_b = cim.e_tran.transpose() * cip.P_tran * cip.B_tran;

  // Computing the scalar value output from the dead-zone modification modulation function
  cim.dead_zone_value_translational = deadZoneModulationFunction(cim.e_tran.transpose(),
                                              cip.dead_zone_delta_translational,
                                              cip.dead_zone_e0_translational);

  // Adaptive laws
  cim.K_hat_x_tran_dot = gradientDeadZoneEMod(cip.Gamma_x_tran,
                                                cim.dead_zone_value_translational,
                                                cim.x_tran,
                                                e_transpose_p_b,
                                                cip.sigma_x_translational,
                                                csm.K_hat_x_tran,
                                                AdaptiveGradientDirection::Negative);

  cim.K_hat_r_tran_dot = gradientDeadZoneEMod(cip.Gamma_r_tran,
                                                cim.dead_zone_value_translational,
                                                cim.r_cmd_tran,
                                                e_transpose_p_b,
                                                cip.sigma_r_translational,
                                                csm.K_hat_r_tran,
                                                AdaptiveGradientDirection::Negative);

  cim.Theta_hat_tran_dot = gradientDeadZoneEMod(cip.Gamma_Theta_tran,
                                                cim.dead_zone_value_translational,
                                                cim.augmented_outer_loop_regressor,
                                                e_transpose_p_b,
                                                cip.sigma_Theta_translational,
                                                csm.Theta_hat_tran,
                                                AdaptiveGradientDirection::Positive);

  // Projection operator - Ball
  // Projection operator K_hat_x
  MatrixProjectionOutput<decltype(csm.K_hat_x_tran)> proj_op_output_K_hat_x_translational =
      _ball_::projectionMatrix(csm.K_hat_x_tran,
                              cim.K_hat_x_tran_dot,
                              cip.projection_x_max_x_translational,
                              cip.projection_epsilon_x_translational);

  cim.K_hat_x_tran_dot = proj_op_output_K_hat_x_translational.projected_matrix;
  cim.proj_op_activated_K_hat_x_translational = proj_op_output_K_hat_x_translational.projection_operator_activated;

  // Projection operator K_hat_r
  MatrixProjectionOutput<decltype(csm.K_hat_r_tran)> proj_op_output_K_hat_r_translational =
      _ball_::projectionMatrix(csm.K_hat_r_tran,
                              cim.K_hat_r_tran_dot,
                              cip.projection_x_max_r_translational,
                              cip.projection_epsilon_r_translational);

  cim.K_hat_r_tran_dot = proj_op_output_K_hat_r_translational.projected_matrix;
  cim.proj_op_activated_K_hat_r_translational = proj_op_output_K_hat_r_translational.projection_operator_activated;

  // Projection operator Theta_hat
  MatrixProjectionOutput<decltype(csm.Theta_hat_tran)> proj_op_output_Theta_hat_translational =
      _ball_::projectionMatrix(csm.Theta_hat_tran,
                              cim.Theta_hat_tran_dot,
                              cip.projection_x_max_Theta_translational,
                              cip.projection_epsilon_Theta_translational);

  cim.Theta_hat_tran_dot = proj_op_output_Theta_hat_translational.projected_matrix;
  cim.proj_op_activated_Theta_hat_translational = proj_op_output_Theta_hat_translational.projection_operator_activated;

  // Adaptive control law
  cim.mu_tran_adaptive << csm.K_hat_x_tran.transpose() * cim.x_tran
                        + csm.K_hat_r_tran.transpose() * cim.r_cmd_tran
                        - csm.Theta_hat_tran.transpose() * cim.augmented_outer_loop_regressor;

  // Compute with the dynamic inversion without aerodynamics
  cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;

}

// Function to compute the outerloop translational control rate in I using the differentiator
void backstepping_geometric::compute_translational_control_rate()
{

  // Compute the internal state for rate of change of mu
  cim.internal_state_mu_x_filter << cip.A_filter_mu * csm.state_mu_x_filter
                                  + cip.B_filter_mu * cim.mu_tran_I(0);

  cim.internal_state_mu_y_filter << cip.A_filter_mu * csm.state_mu_y_filter
                                  + cip.B_filter_mu * cim.mu_tran_I(1);

  cim.internal_state_mu_z_filter << cip.A_filter_mu * csm.state_mu_z_filter
                                  + cip.B_filter_mu * cim.mu_tran_I(2);

  // Compute the rate of change of the translational virtual control input
  cim.mu_tran_I_dot(0) = cip.C_filter_mu * csm.state_mu_x_filter;
  cim.mu_tran_I_dot(1) = cip.C_filter_mu * csm.state_mu_y_filter;
  cim.mu_tran_I_dot(2) = cip.C_filter_mu * csm.state_mu_z_filter;

}

// Compute the orientation commands and the desired total thrust
void backstepping_geometric::compute_u1_R_d()
{

  // Compute the desired total thrust
  cim.u(0) = cim.mu_tran_I.norm();

  // Compute the desired body frame z axis
  cim.b3d = -cim.mu_tran_I / cim.u(0);

  // Compute the desired "heading" vector
  cim.c1 << std::cos(cim.psi_user),
            std::sin(cim.psi_user),
              0.0;

  // Construct an orthonormal triad
  cim.n_hat = cim.b3d.cross(cim.c1);
  cim.sigma = cim.n_hat.norm();
  cim.b2d =  cim.n_hat / cim.sigma;

  cim.b1d = cim.b2d.cross(cim.b3d);

  // Construct the desired rotation matrix
  cim.R_d.col(0) = cim.b1d;
  cim.R_d.col(1) = cim.b2d;
  cim.R_d.col(2) = cim.b3d;

  // Compute R_d_dot
  Matrix3d I = Matrix3d::Identity();

  // compute b3d_dot
  cim.b3d_dot = -1.0 * (1/cim.mu_tran_I.norm()) * (I - cim.b3d * cim.b3d.transpose()) * cim.mu_tran_I_dot;

  // compute b2d_dot
  cim.c1_dot << -1.0 * cim.psi_dot_user * std::sin(cim.psi_user),
                  cim.psi_dot_user * std::cos(cim.psi_user),
                  0.0;

  cim.n_hat_dot = cim.b3d_dot.cross(cim.c1) + cim.b3d.cross(cim.c1_dot);

  cim.b2d_dot = (1/cim.sigma) * (I - cim.b2d * cim.b2d.transpose()) * cim.n_hat_dot;

  // compute b1d_dot
  cim.b1d_dot = cim.b2d_dot.cross(cim.b3d) + cim.b2d.cross(cim.b3d_dot);

  // assign to R_d_dot
  cim.R_d_dot.col(0) = cim.b1d_dot;
  cim.R_d_dot.col(1) = cim.b2d_dot;
  cim.R_d_dot.col(2) = cim.b3d_dot;

  // Desired angular velocity in the desired frame: vee(R_d^T * R_d_dot)
  cim.omega_d_in_K = vee(cim.R_d.transpose() * cim.R_d_dot);

  // Compute a filtered derivative of Omega_d in the desired frame.
  cim.internal_state_omega_x_d_filter << cip.A_filter_omega_d * csm.state_omega_x_d_filter
                                        + cip.B_filter_omega_d * cim.omega_d_in_K(0);

  cim.internal_state_omega_y_d_filter << cip.A_filter_omega_d * csm.state_omega_y_d_filter
                                        + cip.B_filter_omega_d * cim.omega_d_in_K(1);

  cim.internal_state_omega_z_d_filter << cip.A_filter_omega_d * csm.state_omega_z_d_filter
                                        + cip.B_filter_omega_d * cim.omega_d_in_K(2);

  cim.omega_d_dot_in_K(0) = cip.C_filter_omega_d * csm.state_omega_x_d_filter;
  cim.omega_d_dot_in_K(1) = cip.C_filter_omega_d * csm.state_omega_y_d_filter;
  cim.omega_d_dot_in_K(2) = cip.C_filter_omega_d * csm.state_omega_z_d_filter;
}

// Compute the rotational control
void backstepping_geometric::compute_rotational_control()
{
    cim.Q_backstepping = cim.R_d.transpose() * cim.Rji;
    cim.log_Q_vee = so3LogVee(cim.Q_backstepping);
    cim.q_transpose_omega_d = cim.Q_backstepping.transpose() * cim.omega_d_in_K;
    const Eigen::Vector3d relative_rate = cim.omega - cim.q_transpose_omega_d;
    cim.alpha_backstepping = cim.q_transpose_omega_d - cip.kappa_backstepping * cim.log_Q_vee;
    cim.s_backstepping = cim.omega - cim.alpha_backstepping;

    const Eigen::Matrix3d log_rate_map = so3RightJacobianInverse(cim.log_Q_vee);
    // The angular differentiator acts in the desired frame. Transport its output once.
    const Eigen::Vector3d alpha_dot = cim.Q_backstepping.transpose() * cim.omega_d_dot_in_K
                                    + cim.q_transpose_omega_d.cross(cim.omega)
                                    - cip.kappa_backstepping * log_rate_map * relative_rate;
    // Body derivative of the attitude potential 0.5 * phi^T Kp phi.
    Eigen::Vector3d attitude_coupling = log_rate_map.transpose() * (cip.Kp_att * cim.log_Q_vee);

    if (cip.use_constraint) {
        // Barrier constraint, equations (14)--(16): h = s_max^2 - s^T M s must stay positive.
        cim.constraint_alpha = (cim.s_backstepping.transpose() * cip.M_constraint * cim.s_backstepping);
        cim.barrier_h = cip.s_max * cip.s_max - cim.constraint_alpha;
        if (cim.barrier_h <= 0.0) {
            throw std::domain_error(
                "Adaptive backstepping constraint violated: h(s^T M s) must remain positive.");
        }
        cim.V_s = cim.s_backstepping.squaredNorm() / (2.0 * cim.barrier_h);
        cim.adaptive_scale = 1.0 / cim.barrier_h;
        cim.adaptive_metric = Eigen::Matrix3d::Identity() + 2.0 * cim.V_s * cip.M_constraint;
        // Scale the attitude potential by 1/H(0) to preserve the small-error gain.
        // The declared diagonal M allows a componentwise solve for L(s)^-1 c.
        attitude_coupling = (cim.barrier_h / (cip.s_max * cip.s_max))
                          * attitude_coupling.cwiseQuotient(cim.adaptive_metric.diagonal());
    }
    else {
        // Unconstrained
        cim.constraint_alpha = (cim.s_backstepping.transpose() * cim.s_backstepping);
        cim.barrier_h = 0.0;
        cim.V_s = 0.5 * cim.s_backstepping.squaredNorm();
        cim.adaptive_scale = 1.0;
        cim.adaptive_metric = Eigen::Matrix3d::Identity();
    }

    // The same acceleration command belongs to the nominal torque and to the
    // residual inertia regressor. Theta_hat_rot estimates residual coefficients.
    cim.h_backstepping = attitude_coupling + cip.Kd_att * cim.s_backstepping - alpha_dot;
    cim.gyro_regressor << cim.omega(1) * cim.omega(2),
                          cim.omega(0) * cim.omega(2),
                          cim.omega(0) * cim.omega(1);
    cim.augmented_inner_loop_regressor << cim.gyro_regressor, cim.omega, cim.h_backstepping;
    cim.tau_rot_baseline = cim.omega.cross(inertia_matrix_q * cim.omega)
                         - inertia_matrix_q * cim.h_backstepping;

    cim.tau_rot_adaptive = -cip.K_backstepping * cim.s_backstepping
                           - csm.Theta_hat_rot.transpose()
                                 * cim.augmented_inner_loop_regressor;
    cim.tau_rot = cim.tau_rot_baseline + cim.tau_rot_adaptive;

    // Adaptive law for Theta_aug_hat
    cim.Theta_hat_rot_dot = cim.adaptive_scale
                             * cip.Gamma_adap
                             * (cim.augmented_inner_loop_regressor * cim.s_backstepping.transpose())
                             * cim.adaptive_metric;

    // Robust projection of the adaptive update
    const auto projection_output =
        _column_ball_::projectionMatrixColumnsBall(
            csm.Theta_hat_rot,
            cim.Theta_hat_rot_dot,
            cim.log_Q_vee,
            cip.robust_mu,
            cip.projection_x_max_Theta_rotational,
            cip.projection_epsilon_Theta_rotational);

    cim.Theta_hat_rot_dot = projection_output.projected_matrix;
    cim.proj_op_activated_Theta_hat_rotational = projection_output.projection_operator_activated;

    // Assign the control inputs.
    cim.u(1) = cim.tau_rot(0);
    cim.u(2) = cim.tau_rot(1);
    cim.u(3) = cim.tau_rot(2);
}

// Function to compute the normalized thrusts
void backstepping_geometric::compute_normalized_thrusts()
{
	// Compute the individual thrusts in Newtons
  cim.Thrust << mixer_matrix_quadm * cim.u;

	// Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
	cim.Sat_Thrust = (cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST));

	// Compute the final control inputs
	control_input(0) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(0));
	control_input(1) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(1));
	control_input(2) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(2));
	control_input(3) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(3));
}

// Function that is called in control.cpp
void backstepping_geometric::run(const double time_step_rk4_) {
  _integration_stage_::validateStep(time_step_rk4_);
  const bool initialize = startup_.beginRun();
  if (initialize) {
    // Latest settled sample; integrals and adaptive gains retain their zero initial values.
    csm.x_tran_ref = cim.x_tran;
    pack_integrated_state();
  }

  // 2. Compute the translational control input
  compute_translational_control_in_I();

  // 3. Compute the rate of change of the translational control input

  if (initialize) {
    // Initialize the differentiators at the first commanded force.
    csm.state_mu_x_filter = _controller_initialization_::filterEquilibrium(cip.A_filter_mu, cip.B_filter_mu, cim.mu_tran_I(0));
    csm.state_mu_y_filter = _controller_initialization_::filterEquilibrium(cip.A_filter_mu, cip.B_filter_mu, cim.mu_tran_I(1));
    csm.state_mu_z_filter = _controller_initialization_::filterEquilibrium(cip.A_filter_mu, cip.B_filter_mu, cim.mu_tran_I(2));
  }
  compute_translational_control_rate();

  // 4. Compute the thrust needed and the desired rotaion matrix
  compute_u1_R_d();
  if (initialize) {
    // Seed in the same coordinates as the acceleration-filter input.
    csm.state_omega_x_d_filter = _controller_initialization_::filterEquilibrium(cip.A_filter_omega_d, cip.B_filter_omega_d, cim.omega_d_in_K(0));
    csm.state_omega_y_d_filter = _controller_initialization_::filterEquilibrium(cip.A_filter_omega_d, cip.B_filter_omega_d, cim.omega_d_in_K(1));
    csm.state_omega_z_d_filter = _controller_initialization_::filterEquilibrium(cip.A_filter_omega_d, cip.B_filter_omega_d, cim.omega_d_in_K(2));
    compute_u1_R_d();
    pack_integrated_state();
  }


  // 5. Compute the rotational control input
  compute_rotational_control();

  // 6. Compute the normalized thrust - Final Step
  compute_normalized_thrusts();

  // 7. Do the integration
  rk4.do_step(boost::bind(&backstepping_geometric::model, this, bph::_1, bph::_2, bph::_3),
              y, cim.t, time_step_rk4_);

  // Capture the time after the execution of the controller
  cim.alg_end_time = std::chrono::high_resolution_clock::now();

  // Calculate the duration of the execution
  cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                          cim.alg_end_time - cim.alg_start_time).count();

	// 9. Log the Data after all the calculataions
	logger.logLogData();
  startup_.finishRun();

}

// Implementing getter functions from controller_base
float backstepping_geometric::get_t1() const {
	return control_input(0);
}

float backstepping_geometric::get_t2() const {
	return control_input(1);
}

float backstepping_geometric::get_t3() const {
	return control_input(2);
}

float backstepping_geometric::get_t4() const {
	return control_input(3);
}

float backstepping_geometric::get_t5() const {
	return control_input(4);
}

float backstepping_geometric::get_t6() const {
	return control_input(5);
}

float backstepping_geometric::get_t7() const {
	return control_input(6);
}

float backstepping_geometric::get_t8() const {
	return control_input(7);
}

} // namespace _backstepping_geometric_
} // namespace _quadm_
