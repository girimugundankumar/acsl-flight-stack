// Host fixture for the unmodified QRBP controller and its production logger.
#include "MRAC_OBSERVER.hpp"
#include <boost/version.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using Controller = _qrbp_::_mrac_observer_::mrac_observer;
using State = Eigen::Matrix<double, 6, 1>;
using Json = nlohmann::json;
constexpr int mrao_begin = 202;
constexpr int two_layer_begin = 208;
static_assert(NSI == 271, "Reconcile the recorded QRBP observer layout");

void require(bool condition, const std::string& description) {
    if (!condition) throw std::runtime_error(description);
}

template<class Matrix>
std::vector<double> values(const Matrix& matrix) {
    require(matrix.allFinite(), "Nonfinite matrix in trace");
    return {matrix.data(), matrix.data() + matrix.size()};
}

template<class Array, class Matrix>
void check_block(const Array& packed, int start, const Matrix& matrix) {
    require(start + matrix.size() <= static_cast<int>(packed.size()), "Out-of-range block");
    require(matrix.allFinite() && std::equal(matrix.data(), matrix.data() + matrix.size(),
                                             packed.begin() + start),
            "Observer block mismatch at " + std::to_string(start));
}

void check_unpacked(const Controller& c) {
    const auto& s = c.osm;
    check_block(c.y, mrao_begin, s.x_hat_mrao);
    check_block(c.y, two_layer_begin, s.x_hat_2l_mrao);
    check_block(c.y, 214, s.eta_2l_mrao);
    check_block(c.y, 220, s.K_hat_y_mrao);
    check_block(c.y, 229, s.K_hat_y_2l_mrao);
    check_block(c.y, 238, s.Theta_hat_mrao);
    check_block(c.y, 250, s.Theta_hat_2l_mrao);
    check_block(c.y, 262, s.K_hat_g_y_2l_mrao);
}

double check_advance(Controller& c, const decltype(c.y)& before, double dt) {
    decltype(c.y) derivative;
    derivative.fill(std::numeric_limits<double>::quiet_NaN());
    c.model(before, derivative, c.cim.t);
    const auto& o = c.oim;
    check_block(derivative, mrao_begin, o.x_hat_mrao_dot);
    check_block(derivative, two_layer_begin, o.x_hat_2l_mrao_dot);
    check_block(derivative, 214, o.eta_2l_mrao_dot);
    check_block(derivative, 220, o.K_hat_y_mrao_dot);
    check_block(derivative, 229, o.K_hat_y_2l_mrao_dot);
    check_block(derivative, 238, o.Theta_hat_mrao_dot);
    check_block(derivative, 250, o.Theta_hat_2l_mrao_dot);
    check_block(derivative, 262, o.K_hat_g_y_2l_mrao_dot);
    // Quantify frozen-RHS behavior (FS-006) separately from the packing checks.
    double max_residual = 0.0;
    for (std::size_t i = 0; i < c.y.size(); ++i) {
        const double expected = before[i] + dt * derivative[i];
        require(std::isfinite(expected) && std::isfinite(c.y[i]), "Nonfinite packed entry " + std::to_string(i));
        max_residual = std::max(max_residual, std::abs(c.y[i] - expected) / (1.0 + std::abs(expected)));
    }
    return max_residual;
}

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    const std::string scenario = argv[1];
    const std::string output = argv[2];
    require(scenario == "baseline" || scenario == "mrao" || scenario == "two_layer" ||
            scenario == "measurement", "Unknown case");
    std::ifstream config("./src/acsl_flight/params/flight_params/flight_main_params.json");
    const auto timing = Json::parse(config).at("FlightMainParams");
    flight_params params{};
    params.start_time = timing.at("start_time");
    params.controller_rate = timing.at("controller_rate");
    params.landing_start_time = params.start_time + 30.0;
    params.landing_end_time = params.landing_start_time + 5.0;
    params.traj_params.waypoint_times_ = {0.0, 20.0};
    params.traj_params.num_waypts = 2;
    // One constant reference segment, away from trajectory boundaries.
    params.traj_params.piecewise_polynomial_coefficients_ =
        std::vector<std::vector<double>>(3, std::vector<double>(8, 0.0));
    const double dt = params.controller_rate * 0.001;
    Controller c(&params, output);
    const auto& p = c.oip;
    check_block(c.y, 220, p.K_ye_observer);
    check_block(c.y, 229, p.K_ye_observer);
    check_block(c.y, 238, p.Theta_e_observer);
    check_block(c.y, 250, p.Theta_e_observer);
    check_block(c.y, 262, p.K_gye_observer);
    require(!c.oim.first_run_observer, "Unexpected observer initialization before update");

    State sample, perturbation;
    sample << 0.02, -0.01, -0.05, 0.010, -0.015, 0.005;
    perturbation << 0.012, -0.009, 0.006, 0.004, -0.003, 0.002;
    Json trace = {{"dt", dt}, {"boost", BOOST_LIB_VERSION}, {"ticks", Json::array()},
                  {"seed_norms_squared", {p.K_ye_observer.squaredNorm(), p.K_gye_observer.squaredNorm()}},
                  {"outer_radii_squared", {p.projection_x_max_K_hat_y_observer + p.projection_epsilon_K_hat_y_observer,
                                           p.projection_x_max_K_hat_g_y_observer + p.projection_epsilon_K_hat_g_y_observer}}};
    double max_frozen_residual = 0.0;
    for (int tick = 0; tick < 5; ++tick) {
        if (tick == 1 && (scenario == "mrao" || scenario == "two_layer")) {
            const int start = scenario == "mrao" ? mrao_begin : two_layer_begin;
            for (int i = 0; i < perturbation.size(); ++i) c.y[start + i] += perturbation(i);
        }
        if (tick == 1 && scenario == "measurement") sample(0) += 0.03;
        c.update(params.start_time + 0.1 + tick * dt, sample(0), sample(1), sample(2),
                 sample(3), sample(4), sample(5), 1.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.01, -0.02, 0.03);
        check_unpacked(c);
        if (tick == 0) {
            require(c.oim.first_run_observer && c.osm.x_hat_mrao == sample &&
                    c.osm.x_hat_2l_mrao == sample && c.osm.eta_2l_mrao.isZero(0.0),
                    "First update did not seed both observers");
        }
        const auto before = c.y;
        c.run(dt);
        max_frozen_residual = std::max(max_frozen_residual, check_advance(c, before, dt));
        check_block(before, mrao_begin, c.osm.x_hat_mrao);
        check_block(before, two_layer_begin, c.osm.x_hat_2l_mrao);
        const auto& m = c.cim;
        const auto& o = c.oim;
        require(o.y_measured_mrao == sample.tail<3>() && o.y_measured_2l_mrao == sample.tail<3>(),
                "Distributed observer output map");
        require(c.osm.eta_2l_mrao.isZero(0.0) && o.eta_2l_mrao_dot.isZero(0.0) &&
                o.Theta_hat_mrao_dot.isZero(0.0) && o.Theta_hat_2l_mrao_dot.isZero(0.0),
                "Distributed transient or Theta evolution");
        trace["ticks"].push_back({
            {"measured", values(m.x_tran)}, {"reference", values(m.r_user)},
            {"mrao", values(c.osm.x_hat_mrao)}, {"two_layer", values(c.osm.x_hat_2l_mrao)},
            {"mrao_dot", values(o.x_hat_mrao_dot)}, {"two_layer_dot", values(o.x_hat_2l_mrao_dot)},
            {"mrao_gain_dot", values(o.K_hat_y_mrao_dot)}, {"two_layer_gain_dot", values(o.K_hat_y_2l_mrao_dot)},
            {"transient_gain_dot", values(o.K_hat_g_y_2l_mrao_dot)},
            {"gains", std::vector<double>(before.begin() + 220, before.end())},
            {"projection", {int(o.proj_op_activated_K_hat_y_mrao), int(o.proj_op_activated_Theta_hat_mrao),
                            int(o.proj_op_activated_K_hat_y_2l_mrao), int(o.proj_op_activated_Theta_hat_2l_mrao),
                            int(o.proj_op_activated_K_hat_g_y_2l_mrao)}},
            {"next_control_state", std::vector<double>(c.y.begin(), c.y.begin() + mrao_begin)},
            {"next_mrao", std::vector<double>(c.y.begin() + mrao_begin, c.y.begin() + two_layer_begin)},
            {"next_two_layer", std::vector<double>(c.y.begin() + two_layer_begin, c.y.begin() + 214)},
            {"force", values(m.mu_tran_I)}, {"torque", values(m.tau_rot)}, {"thrust", {m.u(0)}},
            {"motors", {c.get_t1(), c.get_t2(), c.get_t3(), c.get_t4()}}
        });
    }
    trace["max_scaled_frozen_residual"] = max_frozen_residual;
    std::ofstream out(output + "/trace.json");
    out << trace.dump() << '\n';
    return out ? 0 : 1;
}
