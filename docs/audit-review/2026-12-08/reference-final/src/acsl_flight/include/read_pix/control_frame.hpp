// SPDX-License-Identifier: BSD-3-Clause
// Shared by QUADM, QRBP and X8. No ROS dependency: tests use this production code.
#ifndef ACSL_CONTROL_FRAME_HPP_
#define ACSL_CONTROL_FRAME_HPP_

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include "vehicle_class.hpp"

namespace _read_pix_ {

struct FrameInitializationOptions {
    // auto: startup_heading with mocap/VIO, otherwise world.
    // Trajectories are always authored in the selected control frame.
    std::string control_frame = "auto";
    double stable_window_s = 1.0;
    unsigned min_samples = 20;
    double odometry_timeout_s = 0.25;
    double max_linear_speed_m_s = 0.15;
    double max_angular_speed_rad_s = 0.15;
    double max_position_change_m = 0.05;
    double max_attitude_change_rad = 0.08726646259971647; // 5 degrees

    void validate() const {
        if (control_frame != "auto" && control_frame != "world" &&
            control_frame != "startup_heading")
            throw std::invalid_argument("OdometryInitialization.control_frame: auto, world or startup_heading");
        for (double v : {stable_window_s, odometry_timeout_s, max_linear_speed_m_s,
                         max_angular_speed_rad_s, max_position_change_m, max_attitude_change_rad})
            if (!std::isfinite(v) || v <= 0.0)
                throw std::invalid_argument("OdometryInitialization limits must be finite and positive");
        if (min_samples < 2 || stable_window_s < odometry_timeout_s ||
            max_attitude_change_rad >= 3.141592653589793)
            throw std::invalid_argument("Invalid odometry acquisition window, sample count or attitude limit");
    }
    bool zero_heading(bool mocap, bool vio) const {
        return control_frame == "startup_heading" ||
               (control_frame == "auto" && (mocap || vio));
    }
};

// Numeric frame values follow the checked-in PX4 VehicleOdometry.msg.
struct OdometryInput {
    uint64_t timestamp = 0, timestamp_sample = 0;
    uint8_t pose_frame = 0, velocity_frame = 0, reset_counter = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity(); // body -> world
    Eigen::Vector3d omega_body = Eigen::Vector3d::Zero();
};

enum class FrameStatus { Acquiring, Captured, Ready, InvalidSample, IgnoredOldSample,
                         EstimatorReset, PoseFrameChanged };

class ControlFrame {
public:
    using Clock = vehicle_state_snapshot::Clock;
    ControlFrame(const FrameInitializationOptions& options, bool zero_heading)
        : options_(options), zero_heading_(zero_heading) { options_.validate(); }

    // false means duplicate/out-of-order data: do not refresh the receipt time.
    // Invalid samples are published as invalid; a discontinuity AFTER capture
    // is latched and cannot silently establish a new frame during a mission.
    bool process(const OdometryInput& in, Clock::time_point now, vehicle_state_snapshot& out) {
        if (fault_) {
            out = last_;
            return true;
        }
        if (captured_ && in.reset_counter != reset_counter_)
            return latch_fault(FrameStatus::EstimatorReset, out);
        if (captured_ && in.pose_frame != pose_frame_)
            return latch_fault(FrameStatus::PoseFrameChanged, out);

        const uint64_t sample = in.timestamp_sample ? in.timestamp_sample : in.timestamp;
        if (!in.timestamp || sample > in.timestamp ||
            static_cast<double>(in.timestamp - sample) * 1.e-6 > options_.odometry_timeout_s ||
            (in.pose_frame != 1 && in.pose_frame != 2) ||
            (in.velocity_frame != in.pose_frame && in.velocity_frame != 3) ||
            !in.position.allFinite() || !in.velocity.allFinite() ||
            !in.omega_body.allFinite() || !in.orientation.coeffs().allFinite() ||
            in.orientation.norm() < 0.5 || in.orientation.norm() > 1.5)
            return invalidate(out);

        // A reset or frame change before capture can also restart source time.
        const bool new_epoch = have_sample_ &&
            (in.reset_counter != reset_counter_ || in.pose_frame != pose_frame_);
        if (!captured_ && new_epoch) {
            have_sample_ = false;
            candidate_ = false;
        }
        if (have_sample_ && sample <= last_sample_) {
            status_ = FrameStatus::IgnoredOldSample;
            return false;
        }
        const auto q = in.orientation.normalized();
        const Eigen::Vector3d velocity_world =
            in.velocity_frame == 3 ? q * in.velocity : in.velocity;
        const double gap = have_sample_ ? std::chrono::duration<double>(now - last_received_).count() : 0.;
        if (gap < 0.) return invalidate(out);
        // A new estimator epoch BEFORE capture starts a new acquisition window.
        have_sample_ = true;
        last_sample_ = sample;
        last_received_ = now;
        if (!captured_) {
            reset_counter_ = in.reset_counter;
            pose_frame_ = in.pose_frame;
            const double horizontal_forward = q.toRotationMatrix().col(0).head<2>().norm();
            const bool stationary = velocity_world.norm() <= options_.max_linear_speed_m_s &&
                in.omega_body.norm() <= options_.max_angular_speed_rad_s &&
                (!zero_heading_ || horizontal_forward >= 0.1);
            if (!stationary) {
                candidate_ = false;
            } else {
                if (!candidate_ || new_epoch || gap > options_.odometry_timeout_s ||
                    (in.position - candidate_position_).norm() > options_.max_position_change_m ||
                    q.angularDistance(candidate_orientation_) > options_.max_attitude_change_rad) {
                    candidate_ = true;
                    candidate_position_ = in.position;
                    candidate_orientation_ = q;
                    candidate_start_ = now;
                    candidate_sample_ = sample;
                    candidate_count_ = 0;
                }
                ++candidate_count_;
                const double duration = std::chrono::duration<double>(now - candidate_start_).count();
                const double sensor_duration = static_cast<double>(sample - candidate_sample_) * 1.e-6;
                if (candidate_count_ >= options_.min_samples &&
                    duration >= options_.stable_window_s && sensor_duration >= options_.stable_window_s) {
                    origin_ = in.position; // capture once, before arming
                    heading_ = std::atan2(q.toRotationMatrix()(1, 0), q.toRotationMatrix()(0, 0));
                    q_local_world_ = Eigen::Quaterniond(Eigen::AngleAxisd(
                        zero_heading_ ? -heading_ : 0., Eigen::Vector3d::UnitZ()));
                    reference_timestamp_ = sample;
                    captured_ = true;
                    status_ = FrameStatus::Captured;
                }
            }
        } else {
            status_ = FrameStatus::Ready;
        }

        if (!captured_) {
            last_.valid = false;
            last_.reference_ready = false;
            status_ = FrameStatus::Acquiring;
            out = last_;
            return true;
        }

        const Eigen::Quaterniond q_local_body = (q_local_world_ * q).normalized();
        const Eigen::Vector3d p = q_local_world_ * (in.position - origin_);
        const Eigen::Vector3d v = q_local_world_ * velocity_world;
        const auto angles = euler321(q_local_body);
        vehicle_state_snapshot state;
        state.pixhawktime = in.timestamp;
        state.sample_time = sample;
        state.received_at = now;
        state.valid = true;
        state.reference_ready = true;
        state.x = p.x(); state.y = p.y(); state.z = p.z();
        state.vx = v.x(); state.vy = v.y(); state.vz = v.z();
        state.q0 = q_local_body.w(); state.q1 = q_local_body.x();
        state.q2 = q_local_body.y(); state.q3 = q_local_body.z();
        state.roll = angles[0]; state.pitch = angles[1]; state.yaw = angles[2];
        // World-frame changes never rotate physical body rates or body inertia.
        state.rollspeed = in.omega_body.x();
        state.pitchspeed = in.omega_body.y();
        state.yawspeed = in.omega_body.z();
        state.initial_position_world = {origin_.x(), origin_.y(), origin_.z()};
        state.initial_yaw_world = heading_;
        state.reference_timestamp = reference_timestamp_;
        state.pose_frame = pose_frame_;
        state.reset_counter = reset_counter_;
        last_ = state;
        out = state;
        return true;
    }

    FrameStatus status() const { return status_; }

    static std::array<double, 3> euler321(const Eigen::Quaterniond& q) {
        const Eigen::Matrix3d r = q.toRotationMatrix();
        const double pitch = std::asin(std::clamp(-r(2, 0), -1., 1.));
        // Keep q authoritative. At exact gimbal lock choose roll = 0.
        if (std::abs(std::cos(pitch)) < 1.e-7)
            return {0., pitch, pitch > 0. ? std::atan2(r(1, 2), r(0, 2))
                                         : std::atan2(-r(1, 2), -r(0, 2))};
        return {std::atan2(r(2, 1), r(2, 2)), pitch, std::atan2(r(1, 0), r(0, 0))};
    }

private:
    bool invalidate(vehicle_state_snapshot& out) {
        candidate_ = false;
        last_.valid = false;
        status_ = FrameStatus::InvalidSample;
        out = last_;
        return true;
    }
    bool latch_fault(FrameStatus status, vehicle_state_snapshot& out) {
        fault_ = true;
        last_.valid = false;
        last_.reference_fault = true;
        status_ = status;
        out = last_;
        return true;
    }
    FrameInitializationOptions options_;
    bool zero_heading_, captured_ = false, candidate_ = false, have_sample_ = false, fault_ = false;
    FrameStatus status_ = FrameStatus::Acquiring;
    uint8_t pose_frame_ = 0, reset_counter_ = 0;
    uint64_t last_sample_ = 0, candidate_sample_ = 0, reference_timestamp_ = 0;
    unsigned candidate_count_ = 0;
    Clock::time_point last_received_{}, candidate_start_{};
    Eigen::Vector3d origin_ = Eigen::Vector3d::Zero(), candidate_position_ = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q_local_world_ = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond candidate_orientation_ = Eigen::Quaterniond::Identity();
    double heading_ = 0.;
    vehicle_state_snapshot last_;
};
} // namespace _read_pix_
#endif
