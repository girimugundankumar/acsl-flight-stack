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
 * File:        vehicle_class.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Getter and setter functions for the vehicle class object.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "vehicle_class.hpp"

vehicle_states::vehicle_states(uint64_t initial_pix_time, double initial_control_time,
    double initial_x, double initial_y, double initial_z,
    double initial_q0, double initial_q1, double initial_q2, double initial_q3,
    double initial_vx, double initial_vy, double initial_vz,
    double initial_rollspeed, double initial_pitchspeed, double initial_yawspeed,
    double initial_roll, double initial_pitch, double initial_yaw)
    : control_time_(initial_control_time) {
    state_.pixhawktime = initial_pix_time;
    state_.x = initial_x;
    state_.y = initial_y;
    state_.z = initial_z;
    state_.q0 = initial_q0;
    state_.q1 = initial_q1;
    state_.q2 = initial_q2;
    state_.q3 = initial_q3;
    state_.vx = initial_vx;
    state_.vy = initial_vy;
    state_.vz = initial_vz;
    state_.rollspeed = initial_rollspeed;
    state_.pitchspeed = initial_pitchspeed;
    state_.yawspeed = initial_yawspeed;
    state_.roll = initial_roll;
    state_.pitch = initial_pitch;
    state_.yaw = initial_yaw;
}

vehicle_state_snapshot vehicle_states::snapshot() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
}
void vehicle_states::publish_snapshot(const vehicle_state_snapshot& value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = value;
}
uint64_t vehicle_states::get_pixhawktime() const { return snapshot().pixhawktime; }
void vehicle_states::set_pixhawktime(uint64_t value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.pixhawktime = value;
    state_.valid = false;
    state_.reference_ready = false;
}
double vehicle_states::get_controltime() const { return control_time_.load(std::memory_order_acquire); }
void vehicle_states::set_controltime(double value) { control_time_.store(value, std::memory_order_release); }
double vehicle_states::get_x() const { return snapshot().x; }
void vehicle_states::set_x(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.x = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_y() const { return snapshot().y; }
void vehicle_states::set_y(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.y = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_z() const { return snapshot().z; }
void vehicle_states::set_z(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.z = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_q0() const { return snapshot().q0; }
void vehicle_states::set_q0(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.q0 = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_q1() const { return snapshot().q1; }
void vehicle_states::set_q1(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.q1 = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_q2() const { return snapshot().q2; }
void vehicle_states::set_q2(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.q2 = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_q3() const { return snapshot().q3; }
void vehicle_states::set_q3(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.q3 = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_vx() const { return snapshot().vx; }
void vehicle_states::set_vx(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.vx = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_vy() const { return snapshot().vy; }
void vehicle_states::set_vy(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.vy = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_vz() const { return snapshot().vz; }
void vehicle_states::set_vz(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.vz = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_rollspeed() const { return snapshot().rollspeed; }
void vehicle_states::set_rollspeed(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.rollspeed = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_pitchspeed() const { return snapshot().pitchspeed; }
void vehicle_states::set_pitchspeed(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.pitchspeed = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_yawspeed() const { return snapshot().yawspeed; }
void vehicle_states::set_yawspeed(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.yawspeed = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_roll() const { return snapshot().roll; }
void vehicle_states::set_roll(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.roll = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_pitch() const { return snapshot().pitch; }
void vehicle_states::set_pitch(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.pitch = value;
    state_.valid = false;
    state_.reference_ready = false;
}

double vehicle_states::get_yaw() const { return snapshot().yaw; }
void vehicle_states::set_yaw(double value) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.yaw = value;
    state_.valid = false;
    state_.reference_ready = false;
}

