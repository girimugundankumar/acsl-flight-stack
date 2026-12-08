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
 * File:        read_pix.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Class definition for reading pixhawk data.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "read_pix.hpp"
#include <functional>
#include <memory>

namespace _read_pix_ {
read_odometryNode::read_odometryNode(vehicle_states* d, flight_params* p, ClockNow now)
    : rclcpp::Node("read_odometry_node"), vehicle_ptr(d),
      frame_(p->odometry_initialization, p->odometry_initialization.zero_heading(p->mocap, p->vio)),
      now_(std::move(now)) {
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(rmw_qos_profile_sensor_data.history, 1),
                          rmw_qos_profile_sensor_data);
    odometry_subscription_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry", qos,
        std::bind(&read_odometryNode::odometry_callback_, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Control frame: %s. Trajectory coordinates use this frame.",
        p->odometry_initialization.zero_heading(p->mocap, p->vio) ? "startup heading" : "incoming world axes");
}

void read_odometryNode::odometry_callback_(const px4_msgs::msg::VehicleOdometry::UniquePtr msg) {
    OdometryInput in;
    in.timestamp = msg->timestamp;
    in.timestamp_sample = msg->timestamp_sample;
    in.pose_frame = msg->pose_frame;
    in.velocity_frame = msg->velocity_frame;
    in.reset_counter = msg->reset_counter;
    in.position = Eigen::Vector3d(msg->position[0], msg->position[1], msg->position[2]);
    in.velocity = Eigen::Vector3d(msg->velocity[0], msg->velocity[1], msg->velocity[2]);
    in.orientation = Eigen::Quaterniond(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);
    in.omega_body = Eigen::Vector3d(msg->angular_velocity[0], msg->angular_velocity[1], msg->angular_velocity[2]);

    vehicle_state_snapshot state;
    if (!frame_.process(in, now_(), state)) return;
    vehicle_ptr->publish_snapshot(state);
    if (state.reference_ready && !capture_reported_) {
        RCLCPP_INFO(get_logger(),
            "Frozen control reference: sample=%llu, p=(%.6f, %.6f, %.6f), yaw=%.6f rad, frame=%u, reset=%u",
            static_cast<unsigned long long>(state.reference_timestamp),
            state.initial_position_world[0], state.initial_position_world[1], state.initial_position_world[2],
            state.initial_yaw_world, static_cast<unsigned>(state.pose_frame),
            static_cast<unsigned>(state.reset_counter));
        capture_reported_ = true;
    }
    if (state.reference_fault && !fault_reported_) {
        RCLCPP_ERROR(get_logger(), "Odometry reference discontinuity (status=%d); restart required.",
                     static_cast<int>(frame_.status()));
        fault_reported_ = true;
    }
}
} // namespace _read_pix_
