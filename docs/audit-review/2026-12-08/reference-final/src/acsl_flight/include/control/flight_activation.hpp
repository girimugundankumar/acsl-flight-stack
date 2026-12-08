// SPDX-License-Identifier: BSD-3-Clause
#ifndef ACSL_FLIGHT_ACTIVATION_HPP_
#define ACSL_FLIGHT_ACTIVATION_HPP_
#include <cmath>
#include <stdexcept>

namespace _control_ {
enum class FlightAction { Prearm, Arm, Idle, Control, Disarm, Finished, Abort };

// One-shot mission. A fault never restarts a controller or jumps into a late
// trajectory segment. After arming, Abort means cease offboard publications
// and let PX4 execute its configured offboard-loss action, not forced disarm.
class FlightActivation {
public:
    FlightActivation(double arm_time, double start_time, double end_time, double timeout)
        : arm_(arm_time), start_(start_time), end_(end_time), timeout_(timeout) {
        if (!std::isfinite(arm_) || !std::isfinite(start_) || !std::isfinite(end_) ||
            !std::isfinite(timeout_) || arm_ < 1.0 || start_ <= arm_ ||
            end_ <= start_ || timeout_ <= 0.)
            throw std::invalid_argument("Require 1 <= arm_time < start_time < end_time and timeout > 0");
    }
    FlightAction step(double t, bool healthy, bool arm_ready) {
        if (done_) return FlightAction::Finished;
        if (aborted_) return FlightAction::Abort;
        if (!std::isfinite(t) || t < 0. || (have_tick_ && t < last_t_) ||
            (armed_ && t - last_t_ > timeout_))
            return abort();
        // Elapsed wall time alone does not prove a continuous prearm stream.
        // Restart its one-second window after a missing heartbeat interval.
        if (!have_tick_ || (!armed_ && (t - last_t_ > timeout_ || t - last_t_ >= 0.5)))
            first_t_ = t;
        last_t_ = t;
        have_tick_ = true;
        if (!armed_) {
            if (t >= start_) return abort(); // no late launch
            if (t < arm_) return FlightAction::Prearm;
            // At least one second of prearm heartbeat, plus stable odometry.
            if (!healthy || !arm_ready || t - first_t_ < 1.0) return abort();
            armed_ = true;
            return FlightAction::Arm;
        }
        if (!healthy) return abort();
        if (t >= end_) {
            done_ = true;
            return FlightAction::Disarm;
        }
        return t >= start_ ? FlightAction::Control : FlightAction::Idle;
    }
    FlightAction abort() { aborted_ = true; return FlightAction::Abort; }
    bool armed_command_sent() const { return armed_; }
private:
    double arm_, start_, end_, timeout_, first_t_ = 0., last_t_ = 0.;
    bool have_tick_ = false, armed_ = false, aborted_ = false, done_ = false;
};
}
#endif
