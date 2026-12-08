// SPDX-License-Identifier: BSD-3-Clause
#include "global_config.hpp"
#include <boost/version.hpp>
#include <array>
#include <cmath>
#include <complex>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Mat = Eigen::Matrix3d;
using Vec = Eigen::Vector3d;
using FilterState = Eigen::Vector2d;
constexpr double dt = 0.01;

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void sample(_picked_controller_& c, double t, double x, double vx, double step = dt) {
    c.update(t, x, 0., -1., vx, 0., 0., 1., 0., 0., 0., 0., 0., 0., 0., 0., 0.);
    c.run(step);
}

flight_params trajectory(bool curved) {
    flight_params p{};
    p.arm_time = 5.;
    p.start_time = 10.;
    p.landing_start_time = 30.;
    p.landing_end_time = 34.;
    p.end_time = 35.;
    p.traj_params.waypoint_times_ = {0., 20.};
    p.traj_params.num_waypts = 2;
    auto& coeff = p.traj_params.piecewise_polynomial_coefficients_;
    coeff.assign(3, std::vector<double>(8, 0.));
    coeff[2][7] = -1.;
    if (curved) {
        coeff[0][6] = .2;  // x = 0.2 t
        coeff[1][5] = .03; // y = 0.03 t^2
    }
    return p;
}

// Particular solution for a ramp at its specified instantaneous input and slope.
FilterState settled_ramp(const Eigen::Matrix2d& A, const FilterState& B, double input, double slope) {
    const auto lu = A.fullPivLu();
    const FilterState state_per_input = lu.solve(-B);
    return state_per_input * input + lu.solve(state_per_input * slope);
}
}

namespace _quadm_::_backstepping_geometric_ {
// Existing test friend of the PR controller. Command-path overrides are confined to the two analytic fixtures.
struct BacksteppingChecks {
    static void startup(bool constrained) {
        auto p = trajectory(true);
        backstepping_geometric c(&p, "start-logs");
        sample(c, 10., 0., .2);
        check(c.cip.use_constraint == constrained, "mode selection");
        const double force_rate = c.cim.mu_tran_I_dot.norm();
        const double rate = c.cim.omega_d_in_K.norm();
        const double accel = c.cim.omega_d_dot_in_K.norm();
        check(c.cim.mu_tran_I.norm() > 1. && rate > .2, "nontrivial startup command");
        check(force_rate < 1e-12 && accel < 1e-12, "first-command filter equilibrium");
        std::cout << "first_run force_norm_N=" << c.cim.mu_tran_I.norm()
                  << " rate_norm_rad_s=" << rate << " force_rate_N_s=" << force_rate
                  << " acceleration_rad_s2=" << accel << '\n';
    }

    static void ramps() {
        auto p = trajectory(false);
        backstepping_geometric c(&p, "ramp-logs");
        sample(c, 10., 0., 0.);
        c.cim.mu_tran_I = Vec(0., 0., -10.);
        c.cim.psi_user = c.cim.psi_dot_user = 0.;
        auto force_state = [&](double input, double slope) {
            return settled_ramp(c.cip.A_filter_mu, c.cip.B_filter_mu, input, slope);
        };
        c.csm.state_mu_x_filter = force_state(0., 1.);
        c.csm.state_mu_y_filter = force_state(0., 0.);
        c.csm.state_mu_z_filter = force_state(-10., 0.);
        c.compute_translational_control_rate();
        c.compute_u1_R_d();
        // For mu=(t,0,-10) at t=0, R_d=R_y(-atan(t/10)).
        const Vec pitch_rate(0., -.1, 0.);
        const Vec difference = c.cim.omega_d_in_K - pitch_rate;
        check(std::abs(c.cim.mu_tran_I_dot.x() - .5) < 1e-12
                && std::abs(c.cim.omega_d_in_K.y() + .05) < 1e-12, "force-ramp characterization");
        check((-c.cim.u(0)*c.cim.R_d.col(2) - c.cim.mu_tran_I).norm() < 1e-12, "commanded thrust vector");
        std::cout << "force_ramp force_rate_N_s=" << c.cim.mu_tran_I_dot.x()
                  << " pitch_rate_rad_s=" << c.cim.omega_d_in_K.y()
                  << " geometric_pitch_rate_rad_s=" << pitch_rate.y()
                  << " rate_error_rad_s=" << difference.norm() << '\n';

        c.csm.state_mu_x_filter = force_state(0., 0.);
        c.compute_translational_control_rate();
        // Vertical constant force, psi(t)=t^2/2. At t=0, Omega=0 and dOmega/dt=e3.
        c.csm.state_omega_z_d_filter = settled_ramp(c.cip.A_filter_omega_d, c.cip.B_filter_omega_d, 0., 1.);
        c.compute_u1_R_d();
        c.compute_rotational_control();
        const Vec required = inertia_matrix_q.col(2);
        check((c.cim.omega_d_dot_in_K - .1*Vec::UnitZ()).norm() < 1e-12, "angular-ramp characterization");
        check((c.cim.tau_rot - .1*required).norm() < 1e-12, "moment from filtered yaw acceleration");
        std::cout << "yaw_ramp accel_rad_s2=" << c.cim.omega_d_dot_in_K.z()
                  << " geometric_accel_rad_s2=1 yaw_moment_Nm=" << c.cim.tau_rot.z()
                  << " geometric_yaw_moment_Nm=" << required.z() << '\n';
    }

    static void replay(double step) {
        auto p = trajectory(false);
        backstepping_geometric c(&p, step == dt ? "replay-10ms" : "replay-5ms");
        const double freq = .5, w = 2.*std::acos(-1.)*freq;
        struct Record { Mat rotation, slope; Vec rate, acceleration; };
        std::vector<Record> records;
        double force_residual = 0.;
        const int start = std::lround(2./step), end = std::lround(6./step), count = end-start;
        for (int i = 0; i <= end; ++i) {
            const double t = i*step;
            sample(c, 10.+t, .005*std::sin(w*t), .005*w*std::cos(w*t), step);
            records.push_back({c.cim.R_d, c.cim.R_d_dot, c.cim.omega_d_in_K, c.cim.omega_d_dot_in_K});
            const double residual = (c.cim.mu_tran_I + c.cim.u(0)*c.cim.R_d.col(2)).norm();
            check(std::isfinite(residual), "finite command geometry");
            force_residual = std::max(force_residual, residual);
        }
        double rotation_sq = 0., rotation_error_sq = 0., accel_sq = 0., accel_error_sq = 0.;
        std::complex<double> rate_true{}, rate_reported{}, accel_true{}, accel_reported{};
        for (int i = start; i < end; ++i) {
            const Mat slope = (records[i+1].rotation-records[i-1].rotation)/(2.*step);
            const Vec accel = (records[i+1].rate-records[i-1].rate)/(2.*step);
            const Mat body_rate = records[i].rotation.transpose()*slope;
            const std::complex<double> weight = std::polar(1., -w*i*step);
            rate_true += weight*(body_rate(0,2)-body_rate(2,0))/2.;
            rate_reported += weight*records[i].rate.y();
            accel_true += weight*accel.y();
            accel_reported += weight*records[i].acceleration.y();
            rotation_sq += slope.squaredNorm();
            rotation_error_sq += (records[i].slope-slope).squaredNorm();
            accel_sq += accel.squaredNorm();
            accel_error_sq += (records[i].acceleration-accel).squaredNorm();
        }
        const double matrix_relative = std::sqrt(rotation_error_sq/rotation_sq);
        const double accel_relative = std::sqrt(accel_error_sq/accel_sq);
        check(rotation_sq > 1e-5 && accel_sq > 1e-5 && force_residual < 1e-10, "excitation and ideal-force identity");
        check(matrix_relative > .4 && matrix_relative < .7 && accel_relative > .8 && accel_relative < 1.1,
              "sampled derivative residuals");
        check(std::abs(rate_true) > .01 && std::abs(accel_true) > .01, "pitch harmonic excitation");
        const auto rate_factor = rate_reported/rate_true, accel_factor = accel_reported/accel_true;
        const double deg = 180./std::acos(-1.);
        std::cout << "sampled_replay dt_s=" << step << " frequency_Hz=" << freq
                  << " first_index=" << start << " count=" << count << " max_command_force_error_N=" << force_residual
                  << " Rd_dot_rms_per_s=" << std::sqrt(rotation_sq/count)
                  << " Rd_dot_error_rms_per_s=" << std::sqrt(rotation_error_sq/count)
                  << " Rd_dot_relative_rms=" << matrix_relative
                  << " Omega_dot_rms_rad_s2=" << std::sqrt(accel_sq/count)
                  << " Omega_dot_error_rms_rad_s2=" << std::sqrt(accel_error_sq/count)
                  << " Omega_dot_relative_rms=" << accel_relative
                  << " pitch_rate_gain=" << std::abs(rate_factor)
                  << " pitch_rate_phase_deg=" << std::arg(rate_factor)*deg
                  << " pitch_accel_gain=" << std::abs(accel_factor)
                  << " pitch_accel_phase_deg=" << std::arg(accel_factor)*deg << '\n';
    }
};
}

int main(int argc, char** argv) {
    try {
        check(argc == 2, "supply constraint mode");
        std::cout << std::setprecision(10) << "mode=" << argv[1] << " boost=" << BOOST_LIB_VERSION << '\n';
        using Checks = _quadm_::_backstepping_geometric_::BacksteppingChecks;
        Checks::startup(std::string(argv[1]) == "constrained");
        Checks::ramps();
        Checks::replay(dt);
        Checks::replay(dt/2.);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
