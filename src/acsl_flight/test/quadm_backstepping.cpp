// SPDX-License-Identifier: BSD-3-Clause
#include "global_config.hpp"
#include <boost/filesystem/operations.hpp>
#include <filesystem>
#include <fstream>
#include <type_traits>
#include <boost/version.hpp>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using Controller = _picked_controller_;
static_assert(std::is_same_v<Controller, _quadm_::_backstepping_geometric_::backstepping_geometric>);
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Coeff = Eigen::Matrix<double, 9, 3>;
const Mat J0 = _quadm_::inertia_matrix_q;
constexpr double dt = .01;
constexpr double eps = 2e-6;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
Mat exp_rotation(const Vec& v) {
    if (v.norm() == 0.) return Mat::Identity();
    return Eigen::AngleAxisd(v.norm(), v.normalized()).toRotationMatrix();
}
Vec log_rotation(const Mat& q) {
    Eigen::AngleAxisd aa(q);
    return aa.angle() * aa.axis();
}
// One temporary working directory per CTest process, including a private copy of its gain file.
class TestRun {
public:
    const std::filesystem::path workspace = std::filesystem::current_path();
    const std::filesystem::path directory = std::filesystem::temp_directory_path()
        / boost::filesystem::unique_path("acsl-quadm-%%%%-%%%%-%%%%").string();
    const std::filesystem::path gains = "src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json";
    explicit TestRun(bool constrained) {
        const std::filesystem::path flight = "src/acsl_flight/params/flight_params/flight_main_params.json";
        std::filesystem::create_directories(directory / flight.parent_path());
        std::filesystem::copy_file(workspace / flight, directory / flight);
        std::filesystem::create_directories(directory / gains.parent_path());
        auto profile = nlohmann::json::parse(std::ifstream(workspace / gains));
        require(profile.at("BACKSTEPPING").at("use_constraint").is_boolean(), "backstepping mode field");
        profile["BACKSTEPPING"]["use_constraint"] = constrained;
        std::ofstream(directory / gains) << profile;
        std::filesystem::current_path(directory);
    }
    ~TestRun() {
        std::error_code error;
        std::filesystem::current_path(workspace, error);
        std::filesystem::remove_all(directory, error);
    }
    void check_log() const {
        boost::log::core::get()->flush();
        const auto base = directory / "logs/BACKSTEPPING_GEOMETRIC";
        require(nlohmann::json::parse(std::ifstream(base / "params" / gains.filename())) ==
                nlohmann::json::parse(std::ifstream(directory / gains)), "archived gain profile");
        std::ifstream stream(base / "controller_log.log");
        std::string header, row;
        std::getline(stream, header);
        require(header.find("Theta_residual_accel") != std::string::npos
                && header.find("Theta_residual_gyro") != std::string::npos
                && header.find("Theta_residual_rate") != std::string::npos
                && static_cast<bool>(std::getline(stream, row)), "production log and residual gain labels");
    }
};
} // namespace

namespace _quadm_::_backstepping_geometric_ {
struct BacksteppingChecks {
    static void set_inputs(Controller&, const Mat&, const Mat&, const Vec&, const Vec&, const Vec&);
    static void tracking(Controller&, bool constrained);
    static void log_chart_sweep(Controller&);
    static void coupled(Controller&, bool constrained);
    static void projection(Controller&);
    static void yaw_recovery(Controller&);
};

void BacksteppingChecks::set_inputs(Controller& c, const Mat& rd, const Mat& r,
                const Vec& w, const Vec& wd, const Vec& a) {
    c.cim.R_d = rd;
    c.cim.Rji = r;
    c.cim.omega = w;
    c.cim.omega_d_in_K = wd;
    c.cim.omega_d_dot_in_K = a;
    c.compute_rotational_control();
}

void BacksteppingChecks::tracking(Controller& c, bool constrained) {
    auto hover = [&](double time) {
        c.update(time, 0., 0., -1., 0., 0., 0., 1., 0., 0., 0., 0., 0., 0., 0., 0., 0.);
    };
    require(c.cip.use_constraint == constrained, "mode did not reach the production parameter loader");
    hover(10.);
    c.run(dt);
    c.assign_from_rk4();
    c.csm.state_omega_z_d_filter(0) = 1. / c.cip.C_filter_omega_d(0);
    c.pack_integrated_state();
    hover(10. + dt);
    c.run(dt);
    const Vec az = Vec::UnitZ();
    require(c.cim.s_backstepping.norm() < 1e-12 && c.cim.log_Q_vee.norm() < 1e-12
            && c.cim.omega_d_in_K.norm() < 1e-12 && (c.cim.omega_d_dot_in_K - az).norm() < 1e-12,
            "failed to establish exact-tracking input through update/run");
    const std::array<float, 4> active{c.get_t1(), c.get_t2(), c.get_t3(), c.get_t4()};
    require(std::all_of(active.begin(), active.end(), [](float value) { return std::isfinite(value) && value > 0.; }),
            "four finite QUADM outputs");
    require(c.get_t5() == 0. && c.get_t6() == 0. && c.get_t7() == 0. && c.get_t8() == 0.,
            "four inactive PX4 channels");
    require(std::all_of(c.y.begin(), c.y.end(), [](double value) { return std::isfinite(value); }),
            "finite packed RK state");
    require((c.cim.u.tail<3>() - c.cim.tau_rot).norm() < 1e-12, "moment did not reach command");
    std::cout << "actual update/run, +1 rad/s^2 yaw: torque [N m] = "
              << c.cim.tau_rot.transpose() << ", required = " << (J0 * az).transpose() << '\n';
    require((c.cim.tau_rot - J0 * az).norm() < 1e-12, "yaw acceleration sign");
    c.csm.Theta_hat_rot.setZero();
    for (double sign : {-1., 1.}) {
        set_inputs(c, Mat::Identity(), Mat::Identity(), Vec::Zero(), Vec::Zero(), sign * az);
        require((c.cim.tau_rot - sign * J0 * az).norm() < 1e-13, "signed exact-tracking torque");
        require(c.cim.Theta_hat_rot_dot.norm() == 0., "adaptive update at exact tracking");
    }
    const Vec w(.7, -.9, 1.2);
    set_inputs(c, Mat::Identity(), Mat::Identity(), w, w, Vec::Zero());
    const Vec gyro = w.cross(J0 * w);
    require((c.cim.tau_rot - gyro).norm() < 1e-13, "gyroscopic moment");
    std::cout << "mixed-rate gyro moment error [N m] = " << (c.cim.tau_rot - gyro).norm() << '\n';
    const Mat q = exp_rotation(Vec(.52, -.21, .4));
    const Vec a(.5, -.2, .6);
    auto moment_increment = [&](const Mat& rotation) -> Vec {
        set_inputs(c, Mat::Identity(), rotation, Vec::Zero(), Vec::Zero(), Vec::Zero());
        const Vec before = c.cim.tau_rot;
        set_inputs(c, Mat::Identity(), rotation, Vec::Zero(), Vec::Zero(), a);
        return c.cim.tau_rot - before;
    };
    require((moment_increment(Mat::Identity()) - J0 * a).norm() < 1e-13, "identity-frame acceleration increment");
    double mismatch = (moment_increment(q) - J0 * q.transpose() * a).norm();
    require(mismatch < 1e-13, "transported acceleration witness");
    std::cout << "acceleration increment error after transport [N m] = " << mismatch << '\n';
    c.csm.Theta_hat_rot.setZero();
}

void BacksteppingChecks::log_chart_sweep(Controller& c) {
    const Mat shipped_gain = c.cip.Kp_att;
    c.cip.Kp_att = Mat::Identity();
    c.cip.use_constraint = false;
    const Mat rd = exp_rotation(Vec(.42, .15, -.36));
    const Vec wd(-.2, .5, .45), a(.3, .1, -.44);
    double maximum = 0.;
    int count = 0;
    for (double angle : {0., 5e-9, 2e-5, .00095, .00105, .4, 1.7, 2.8}) {
        for (const Vec& axis : {Vec(1., -2., .5), Vec(-.5, 1., 2.)}) {
            const Vec phi = angle * axis.normalized();
            const Mat q = exp_rotation(phi), r = rd * q;
            for (const Vec& w : {Vec(.6, .1, -.3), Vec(-.2, .7, .55)}) {
                auto alpha = [&](double t) -> Vec {
                    const Mat qt = (rd * exp_rotation(t * wd + .5 * t * t * a)).transpose()
                                   * (r * exp_rotation(t * w));
                    return qt.transpose() * (wd + t*a) - c.cip.kappa_backstepping * log_rotation(qt);
                };
                const Vec independent = (alpha(eps) - alpha(-eps)) / (2.*eps);
                set_inputs(c, rd, r, w, wd, a);
                const Vec inferred = c.cim.log_Q_vee + c.cip.Kd_att * c.cim.s_backstepping - c.cim.h_backstepping;
                const double error = (independent - inferred).norm();
                require(error < 4e-8,
                        "log-chart finite difference across angle and body-rate cases");
                maximum = std::max(maximum, error);
                ++count;
            }
        }
    }
    c.cip.Kp_att = shipped_gain;
    std::cout << "log-chart sweep: " << count << " samples, max alpha-dot error [rad/s^2] = "
              << maximum << '\n';
}

void BacksteppingChecks::coupled(Controller& c, bool barrier) {
    c.cip.use_constraint = barrier;
    c.cip.s_max = 1.35;
    c.cip.M_constraint = Vec(.08, .14, .10).asDiagonal();
    const Vec phi(.29, -.22, .32), w(.63, -.42, .33), wd(-.35, .27, .46), a(.61, -.72, .28);
    const Mat rd = exp_rotation(Vec(-.3, .12, .41)), q = exp_rotation(phi), r = rd * q;
    const double k = c.cip.kappa_backstepping;
    const Vec e = log_rotation(q), v = q.transpose() * wd, s = w - v + k * e;
    auto alpha = [&](double t) -> Vec {
        // Both attitudes move; wd(t) and its derivative agree at t=0.
        Mat qt = (rd * exp_rotation(t * wd + .5 * t * t * a)).transpose() * (r * exp_rotation(t * w));
        return qt.transpose() * (wd + t * a) - k * log_rotation(qt);
    };
    const Vec alpha_dot = (alpha(eps) - alpha(-eps)) / (2. * eps);
    const double h0 = c.cip.s_max * c.cip.s_max;
    const Mat P = c.cip.Kp_att / (barrier ? h0 : 1.);
    const Mat M = c.cip.M_constraint;
    auto potential = [&](const Mat& rotation) {
        const Vec err = log_rotation(rotation);
        return .5 * err.dot(P * err);
    };
    auto energy = [&](const Vec& u) {
        return .5 * u.squaredNorm() / (barrier ? h0 - u.dot(M * u) : 1.);
    };
    Vec coupling, energy_gradient;
    for (int j = 0; j < 3; ++j) {
        const Vec delta = eps * Vec::Unit(j);
        coupling(j) = (potential(q * exp_rotation(delta)) - potential(q * exp_rotation(-delta))) / (2. * eps);
        energy_gradient(j) = (energy(s + delta) - energy(s - delta)) / (2. * eps);
    }
    Mat L = Mat::Identity();
    if (barrier) {
        const double H = h0 - s.dot(M * s);
        require(H > 0., "interior fixture");
        L = Mat::Identity() / H + s.squaredNorm() / (H * H) * M;
    }
    require((L * s - energy_gradient).norm() < 5e-8, "finite difference of barrier gradient");
    c.csm.Theta_hat_rot.setZero();
    set_inputs(c, rd, r, w, wd, a);
    const Vec target = L.ldlt().solve(coupling) + c.cip.Kd_att * s;
    const Vec inferred = target - c.cim.h_backstepping;
    const double derivative_error = (inferred - alpha_dot).norm();
    require(derivative_error < 2e-8, "moving-reference log derivative");
    const double gradient_error = (c.cim.adaptive_scale * c.cim.adaptive_metric * s - energy_gradient).norm();
    require(gradient_error < 5e-8, "adaptive error metric");

    // Physical test plant: known products of inertia, uncertain diagonal inertia and matched linear moment.
    const Vec d(.0011, -.0005, .0014);
    const Mat delta_J = d.asDiagonal(), J = J0 + delta_J;
    Mat D; D << .002, -.001, 0., .0003, .001, .0002, 0., .0004, -.001;
    Coeff ideal = Coeff::Zero();
    ideal.topRows<3>() = Vec(d.y()-d.z(), d.z()-d.x(), d.x()-d.y()).asDiagonal();
    ideal.middleRows<3>(3) = D.transpose();
    ideal.bottomRows<3>() = delta_J;
    c.csm.Theta_hat_rot = ideal;
    c.compute_rotational_control();
    const Vec gyro = w.cross(J*w);
    const Vec sdot = J.ldlt().solve(c.cim.tau_rot + D * w - gyro) - alpha_dot;
    const Vec wanted = -target - J.ldlt().solve(c.cip.K_backstepping * s);
    const double ideal_error = (sdot - wanted).norm();
    require(ideal_error < 2e-8, "constant residual gains, rate dynamics");

    // With nonideal estimates, the parameter-error energy must cancel the actual update.
    const Coeff offset = Coeff::Constant(.00041);
    c.csm.Theta_hat_rot = ideal + offset;
    c.compute_rotational_control();
    require(!c.cim.proj_op_activated_Theta_hat_rotational, "fixture must be inside the projection inner ball");
    const Vec sdot_off = J.ldlt().solve(c.cim.tau_rot + D * w - gyro) - alpha_dot;
    const double param_power = (offset.transpose() * c.cip.Gamma_adap.ldlt().solve(c.cim.Theta_hat_rot_dot)
                                * J.inverse()).trace();
    const double actual_power = coupling.dot(w - v) + energy_gradient.dot(sdot_off) + param_power;
    const double predicted = -k * e.dot(P * e)
                           - energy_gradient.dot(c.cip.Kd_att * s + J.ldlt().solve(c.cip.K_backstepping*s));
    const double power_error = std::abs(actual_power - predicted);
    require(power_error < 5e-6, "composite energy identity");
    std::cout << (barrier ? "constrained" : "unconstrained")
              << " | alpha-dot error = " << derivative_error << " | energy-gradient error = " << gradient_error
              << " | ideal s-dot error = " << ideal_error << " | composite power error = " << power_error << '\n';
    c.csm.Theta_hat_rot.setZero();
}

// Trigger projection at the outer radius with a nonzero attitude error.
void BacksteppingChecks::projection(Controller& c) {
    c.cip.use_constraint = false;
    c.csm.Theta_hat_rot.setZero();
    const Vec w(.8, 0., 0.);
    const Mat rotation = exp_rotation(Vec(.0001, 0., 0.));
    set_inputs(c, Mat::Identity(), rotation, w, Vec::Zero(), Vec::Zero());
    const Coeff raw = c.cim.Theta_hat_rot_dot;
    const double radius = std::sqrt(c.cip.projection_x_max_Theta_rotational
                                    + c.cip.projection_epsilon_Theta_rotational);
    c.csm.Theta_hat_rot.col(0) = radius * raw.col(0).normalized();
    c.compute_rotational_control();
    require(c.cim.proj_op_activated_Theta_hat_rotational, "outward projection must activate");
    require(std::abs(c.csm.Theta_hat_rot.col(0).dot(c.cim.Theta_hat_rot_dot.col(0))) < 1e-13,
            "projection must remove the outward radial update");
    require((c.cim.Theta_hat_rot_dot.rightCols<2>() - raw.rightCols<2>()).norm() < 1e-13,
            "other coefficient columns must keep their candidate update");
}

// Hold position at hover and propagate only the independent rigid-body attitude plant.
void BacksteppingChecks::yaw_recovery(Controller& c) {
    const double initial_angle = 5. * std::acos(-1.) / 180.;
    Mat rotation = exp_rotation(initial_angle * Vec::UnitZ());
    Vec omega = Vec::Zero();
    Mat plant_inertia = J0;
    plant_inertia.diagonal() += Vec(.0011, -.0005, .0014);
    const auto inertia_solver = plant_inertia.ldlt();
    constexpr int samples = 200;
    for (int i = 0; i < samples; ++i) {
        const Eigen::Quaterniond q(rotation);
        c.update(10. + i * dt, 0., 0., -1., 0., 0., 0., q.w(), q.x(), q.y(), q.z(),
                 std::atan2(rotation(2, 1), rotation(2, 2)), std::asin(-rotation(2, 0)),
                 std::atan2(rotation(1, 0), rotation(0, 0)), omega.x(), omega.y(), omega.z());
        c.run(dt);
        const auto& f = c.cim.Sat_Thrust;
        // Recover the applied moment from the four motor forces and the QUADM geometry.
        const Vec moment(LY * (-f(0) + f(1) + f(2) - f(3)),
                         LX * ( f(0) - f(1) + f(2) - f(3)),
                         CT_MOTOR * (f(0) + f(1) - f(2) - f(3)));
        require((moment - c.cim.tau_rot).norm() < 1e-10, "unsaturated moment from the four-motor mixer");
        auto acceleration = [&](const Vec& rate) -> Vec {
            return inertia_solver.solve(moment - rate.cross(plant_inertia * rate));
        };
        const Vec midpoint_rate = omega + .5 * dt * acceleration(omega);
        rotation *= exp_rotation(dt * midpoint_rate);
        omega += dt * acceleration(midpoint_rate);
        require(rotation.allFinite() && omega.allFinite(), "finite attitude trajectory");
        if (c.cip.use_constraint)
            require(c.cim.barrier_h > 0., "yaw recovery stayed inside the rate-error ellipsoid");
    }
    const double final_angle = log_rotation(rotation).norm();
    std::cout << "2 s yaw recovery, initial 5 deg, final attitude error [deg] = "
              << final_angle * 180. / std::acos(-1.) << ", final rate [rad/s] = " << omega.norm() << '\n';
    require(final_angle < .01 * initial_angle && omega.norm() < .005, "yaw recovery on the perturbed attitude plant");
}

} // namespace _quadm_::_backstepping_geometric_

int main(int argc, char** argv) {
    try {
        require(argc == 2, "expected constrained or unconstrained");
        const std::string mode(argv[1]);
        require(mode == "constrained" || mode == "unconstrained", "unknown mode");
        const bool constrained = mode == "constrained";
        TestRun files(constrained);
        flight_params params{};
        params.arm_time = 5.; params.start_time = 10.;
        params.landing_start_time = 30.; params.landing_end_time = 34.; params.end_time = 35.;
        params.traj_params.waypoint_times_ = {0., 20.}; params.traj_params.num_waypts = 2;
        params.traj_params.piecewise_polynomial_coefficients_ = std::vector<std::vector<double>>(3, std::vector<double>(8, 0.));
        params.traj_params.piecewise_polynomial_coefficients_[2][7] = -1.;
        Controller c(&params, (files.directory / "logs").string());
        using Checks = _quadm_::_backstepping_geometric_::BacksteppingChecks;
        std::cout << std::setprecision(10) << "Boost " << BOOST_LIB_VERSION << ", " << mode << '\n';
        Checks::tracking(c, constrained);
        Checks::log_chart_sweep(c);
        Checks::coupled(c, constrained);
        Checks::projection(c);
        files.check_log();
        Controller rollout(&params, (files.directory / "rollout_logs").string());
        Checks::yaw_recovery(rollout);
    } catch (const std::exception& error) {
        std::cerr << "Failed check: " << error.what() << '\n';
        return 1;
    }
}
