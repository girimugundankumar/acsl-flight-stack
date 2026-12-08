// SPDX-License-Identifier: BSD-3-Clause
#ifndef ACSL_CONTROLLER_INITIALIZATION_HPP_
#define ACSL_CONTROLLER_INITIALIZATION_HPP_

#include <Eigen/Dense>
#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace _controller_initialization_ {

// Equilibrium for a held input of x_dot = A*x+B*u. Use the actual first
// command, not a presumed hover value. A singular filter is a configuration
// error, not a reason to silently fall back to an uninitialized state.
inline Eigen::Vector2d filterEquilibrium(const Eigen::Matrix2d& A,
                                        const Eigen::Vector2d& B, double input) {
    if (!A.allFinite() || !B.allFinite() || !std::isfinite(input))
        throw std::invalid_argument("YAW-04: nonfinite filter or initial command");
    const Eigen::FullPivLU<Eigen::Matrix2d> lu(A);
    if (!lu.isInvertible())
        throw std::invalid_argument("YAW-04: filter has no unique equilibrium");
    const Eigen::Vector2d state = lu.solve(-B * input);
    if (!state.allFinite() || (A*state+B*input).norm() > 1.e-10*(1.+(B*input).norm()))
        throw std::invalid_argument("YAW-04: invalid filter equilibrium");
    return state;
}

// One controller instance per mission. Acquisition/freshness and arm/start
// timing belong to the node; this guard never resets sensor filters or frames.
class Startup {
public:
    void observe(double time, std::initializer_list<double> values,
                 double q0, double q1, double q2, double q3) {
        if (failed_) throw std::logic_error("YAW-04: failed controller requires a new instance");
        bool valid = std::isfinite(time) && time >= 0.;
        for (double v : values) valid = valid && std::isfinite(v);
        const double norm = std::hypot(std::hypot(q0,q1),std::hypot(q2,q3));
        valid = valid && std::isfinite(norm) && norm > 1.e-12;
        if (!valid || (observed_ && time < last_time_)) {
            failed_ = true;
            throw std::invalid_argument("YAW-04: invalid sample or mission time reversal");
        }
        observed_ = true;
        last_time_ = time;
        failed_ = true; // A failed trajectory/state update must not authorize run().
    }
    void finishUpdate() { failed_ = false; }
    bool beginRun() {
        if (!observed_ || failed_)
            throw std::logic_error("YAW-04: run requires a valid update and an unfaulted instance");
        // Any exception during run latches failure; no retry of partial state.
        failed_ = true;
        return pending_;
    }
    void finishRun() { pending_ = false; failed_ = false; }
private:
    bool observed_ = false, pending_ = true, failed_ = false;
    double last_time_ = 0.;
};
} // namespace _controller_initialization_
#endif
