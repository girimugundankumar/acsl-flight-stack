// FS-003 regression: included by run_mrac_pid_packing_test.py after the actual
// controller implementation. These checks exercise packing contracts, not the
// correctness of the cached control-law derivatives (FS-002/FS-006).
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using State = decltype(std::declval<Controller>().y);

struct PackingBlock {
    const char* name;
    double* data;
    std::size_t size;
    bool reset;
};

template<class Matrix>
PackingBlock block(const char* name, Matrix& value, bool reset = false) {
    return {name, value.data(), static_cast<std::size_t>(value.size()), reset};
}

// Reviewed active layout, in packed order. Sizes come from the production
// matrix types, not duplicated scalar dimensions. Four declared but unused
// filter vectors are deliberately excluded; see the FS-003 review.
std::vector<PackingBlock> layout(Controller& c) {
    auto& s = c.csm;
    return {
        block("state_roll_d_filter_q", s.state_roll_d_filter_q),
        block("state_pitch_d_filter_q", s.state_pitch_d_filter_q),
        block("state_roll_dot_d_filter_q", s.state_roll_dot_d_filter_q),
        block("state_pitch_dot_d_filter_q", s.state_pitch_dot_d_filter_q),
        block("state_pitch_d_filter_b", s.state_pitch_d_filter_b),
        block("state_yaw_d_filter_b", s.state_yaw_d_filter_b),
        block("state_pitch_dot_d_filter_b", s.state_pitch_dot_d_filter_b),
        block("state_yaw_dot_d_filter_b", s.state_yaw_dot_d_filter_b),
        block("e_tran_pos_I", s.e_tran_pos_I),
        block("e_eta_I", s.e_eta_I, true),
        block("x_tran_ref", s.x_tran_ref),
        block("e_tran_pos_ref_I", s.e_tran_pos_ref_I),
        block("K_hat_x_tran", s.K_hat_x_tran),
        block("K_hat_r_tran", s.K_hat_r_tran),
        block("Theta_hat_tran", s.Theta_hat_tran),
        block("e_omega_ref_I", s.e_omega_ref_I, true),
        block("omega_ref_rot", s.omega_ref_rot, true),
        block("K_hat_x_rot", s.K_hat_x_rot, true),
        block("K_hat_r_rot", s.K_hat_r_rot, true),
        block("Theta_hat_rot", s.Theta_hat_rot, true),
    };
}

void seed_cached_derivatives(Controller& c, double value) {
    auto& m = c.cim;
    m.internal_state_roll_d_filter_q.setConstant(value);
    m.internal_state_pitch_d_filter_q.setConstant(value);
    m.internal_state_roll_dot_d_filter_q.setConstant(value);
    m.internal_state_pitch_dot_d_filter_q.setConstant(value);
    m.internal_state_pitch_d_filter_b.setConstant(value);
    m.internal_state_yaw_d_filter_b.setConstant(value);
    m.internal_state_pitch_dot_d_filter_b.setConstant(value);
    // Both are finite here to isolate FS-003; their selection is FS-002.
    m.internal_state_yaw_dot_d_filter_q.setConstant(value);
    m.internal_state_yaw_dot_d_filter_b.setConstant(value);
    m.e_tran_pos.setConstant(value);
    m.e_eta.setConstant(value);
    m.x_tran_ref_dot.setConstant(value);
    m.e_tran_pos_ref.setConstant(value);
    m.K_hat_x_tran_dot.setConstant(value);
    m.K_hat_r_tran_dot.setConstant(value);
    m.Theta_hat_tran_dot.setConstant(value);
    m.e_omega_ref.setConstant(value);
    m.omega_ref_dot_rot.setConstant(value);
    m.K_hat_x_rot_dot.setConstant(value);
    m.K_hat_r_rot_dot.setConstant(value);
    m.Theta_hat_rot_dot.setConstant(value);
}

int main() {
    flight_params params{};
    params.arm_time = 5.;
    params.start_time = 10.;
    params.traj_params.waypoint_times_ = {0., 20.};
    params.traj_params.num_waypts = 2;
    params.traj_params.piecewise_polynomial_coefficients_ =
        std::vector<std::vector<double>>(3, std::vector<double>(8, 0.));
    Controller controller(&params, "fs003-no-logging");
    auto blocks = layout(controller);
    std::size_t active = 0;
    for (const auto& b : blocks) active += b.size;
    int checks = 0, failures = 0;
    auto check = [&](bool condition, const std::string& label) {
        ++checks;
        if (!condition) { ++failures; std::cerr << "FAIL: " << label << '\n'; }
    };
    std::cout << "NSI=" << controller.y.size() << "; active scalars=" << active
              << "; active blocks=" << blocks.size() << '\n';
    check(controller.y.size() == active, "array size equals complete active layout");
    // A smaller mutated array must fail without letting the unchecked
    // production unpack helper read past its end.
    if (controller.y.size() < active) return 1;

    const double nan = std::numeric_limits<double>::quiet_NaN();
    seed_cached_derivatives(controller, 0.125);
    State rhs;
    rhs.fill(nan);
    controller.dy.fill(0.0);  // Does not initialize the independent rhs argument.
    controller.model(controller.y, rhs, 0.0);
    std::size_t unwritten = 0;
    for (double value : rhs) if (std::isnan(value)) ++unwritten;
    std::cout << "Unwritten derivative entries=" << unwritten << '\n';
    check(unwritten == 0, "model overwrites every independent derivative entry");
    for (std::size_t i = 0; i < rhs.size(); ++i)
        check(rhs[i] == 0.125, "derivative coverage at " + std::to_string(i));

    for (std::size_t i = 0; i < controller.y.size(); ++i) controller.y[i] = 1000. + i;
    for (const auto& b : blocks) std::fill(b.data, b.data + b.size, nan);
    controller.assign_from_rk4();
    std::size_t offset = 0;
    for (const auto& b : blocks) {
        for (std::size_t i = 0; i < b.size; ++i)
            check(b.data[i] == 1000. + offset + i, std::string("unpack ") + b.name);
        offset += b.size;
    }
    check(offset == controller.y.size(), "unpack consumes entire array");

    for (std::size_t i = 0; i < controller.y.size(); ++i) controller.y[i] = 2000. + i;
    for (const auto& b : blocks) std::fill(b.data, b.data + b.size, nan);
    controller.zeros.fill(0.0);
    controller.reset_integrator_states();
    offset = 0;
    for (const auto& b : blocks) {
        for (std::size_t i = 0; i < b.size; ++i) {
            const double expected = b.reset ? 0.0 : 2000. + offset + i;
            check(b.data[i] == expected, std::string("reset member ") + b.name);
            check(controller.y[offset + i] == expected, std::string("reset array ") + b.name);
        }
        offset += b.size;
    }
    check(offset == controller.y.size(), "reset covers entire array");

    // Poison each Boost-owned stage output before the actual callback. This
    // exposes the missing writes deterministically, without reading
    // uninitialized storage. The constant RHS has an exact one-step solution.
    State initial;
    for (std::size_t i = 0; i < initial.size(); ++i) initial[i] = 0.01 * i;
    controller.y = initial;
    int calls = 0;
    auto system = [&](const State& state, State& derivative, double time) {
        ++calls;
        derivative.fill(nan);
        controller.model(state, derivative, time);
    };
    controller.rk4.do_step(system, controller.y, 0., 0.008);
    check(calls == 4, "all four RK4 derivative evaluations exercised");
    for (std::size_t i = 0; i < controller.y.size(); ++i)
        check(std::isfinite(controller.y[i]) &&
              std::abs(controller.y[i] - (initial[i] + 0.001)) < 1.e-12,
              "constant-RHS RK4 value at " + std::to_string(i));
    std::cout << (failures ? "FAIL" : "PASS") << ": " << checks << " checks; "
              << failures << " failures\n";
    return failures ? 1 : 0;
}
