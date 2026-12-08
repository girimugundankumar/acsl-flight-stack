// Focused host regression compiled with MRAC_PID.cpp and a silent logger.
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace _qrbp_;

template<class Matrix>
void check_activity(const Matrix& x, bool active, const char* name) {
    if (!x.allFinite() || (x.cwiseAbs().maxCoeff() > 0.0) != active)
        throw std::runtime_error(name);
}

void exercise(const char* diagnostic, bool enabled, bool biplane) {
    flight_params params{};
    params.arm_time = 5.;
    params.start_time = 10.;
    params.traj_params.waypoint_times_ = {0., 20.};
    params.traj_params.num_waypts = 2;
    params.traj_params.piecewise_polynomial_coefficients_ =
        std::vector<std::vector<double>>(3, std::vector<double>(8, 0.));
    Controller c(&params, "fs039-no-logging");
    if (enabled) c.read_params(diagnostic);
    c.assign_from_rk4();
    is_biplane = biplane;
    c.cip.inertia_matrix = biplane ? inertia_matrix_b : inertia_matrix_q;
    auto& m = c.cim;
    auto& s = c.csm;
    // Supply finite samples at the two control routines' interfaces.
    m.x_tran << 0.2, -0.1, 0.3, 0.5, -0.2, 0.1;
    m.r_user << 0.1, 0.2, -0.3;
    m.r_dot_user.setZero();
    m.r_ddot_user.setZero();
    m.outer_loop_regressor.setConstant(0.15);
    m.inner_loop_regressor.setConstant(0.25);
    m.aero.dyn.outer_loop_dynamic_inv.setZero();
    m.aero.dyn.inner_loop_dynamic_inv.setZero();
    m.omega_rot << 0.15, -0.2, 0.3;
    m.eta_rot << 0.1, 0.2, 0.3;
    m.eta_rot_d.setZero();
    m.eta_rot_rate.setZero();
    m.eta_rot_rate_d.setZero();
    m.eta_rot_acceleration_d.setZero();
    m.Jacobian.setIdentity();
    m.Jacobian_dot.setZero();
    m.internal_state_roll_d_filter_q.setZero();
    m.internal_state_pitch_d_filter_q.setZero();
    m.internal_state_roll_dot_d_filter_q.setZero();
    m.internal_state_pitch_dot_d_filter_q.setZero();
    m.internal_state_pitch_d_filter_b.setZero();
    m.internal_state_yaw_d_filter_b.setZero();
    m.internal_state_pitch_dot_d_filter_b.setZero();
    m.internal_state_yaw_dot_d_filter_q.setZero(); // slot read by pinned dev
    m.internal_state_yaw_dot_d_filter_b.setZero();

    for (int tick = 0; tick < 3; ++tick) {
        c.compute_translational_control_in_I();
        c.compute_rotational_control();
        const bool estimates_active = enabled && tick > 0;
        check_activity(m.K_hat_x_tran_dot, enabled, "outer Kx derivative");
        check_activity(m.K_hat_r_tran_dot, enabled, "outer Kr derivative");
        check_activity(m.Theta_hat_tran_dot, enabled, "outer Theta derivative");
        check_activity(m.K_hat_x_rot_dot, enabled, "inner Kx derivative");
        check_activity(m.K_hat_r_rot_dot, enabled, "inner Kr derivative");
        check_activity(m.Theta_hat_rot_dot, enabled, "inner Theta derivative");
        check_activity(s.K_hat_x_tran, estimates_active, "outer Kx");
        check_activity(s.K_hat_r_tran, estimates_active, "outer Kr");
        check_activity(s.Theta_hat_tran, estimates_active, "outer Theta");
        check_activity(s.K_hat_x_rot, estimates_active, "inner Kx");
        check_activity(s.K_hat_r_rot, estimates_active, "inner Kr");
        check_activity(s.Theta_hat_rot, estimates_active, "inner Theta");
        check_activity(m.mu_tran_adaptive, estimates_active, "adaptive force");
        check_activity(m.tau_rot_adaptive, estimates_active, "adaptive torque");
        check_activity(m.mu_tran_baseline, true, "baseline force");
        check_activity(m.tau_rot_baseline, true, "baseline torque");

        auto rhs = [&](const auto& state, auto& derivative, double t) {
            derivative.fill(0.); // FS-003 leaves four trailing slots unwritten.
            c.model(state, derivative, t);
        };
        c.rk4.do_step(rhs, c.y, 0.001 * tick, 0.001);
        c.assign_from_rk4();
    }
    std::cout << (enabled ? "diagnostic" : "shipped") << " / "
              << (biplane ? "biplane" : "quadcopter")
              << " PASS, tick 2 adaptive norms (N, Nm): "
              << m.mu_tran_adaptive.norm() << ", " << m.tau_rot_adaptive.norm() << '\n';
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    for (bool enabled : {false, true})
        for (bool biplane : {false, true})
            exercise(argv[1], enabled, biplane);
}
