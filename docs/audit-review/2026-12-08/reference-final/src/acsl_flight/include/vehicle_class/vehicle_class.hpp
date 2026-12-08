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
 * File:        vehicle_class.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Header for the vehicle class object. This stores all the data of the states for any vehicle.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef VEHICLE_CLASS_HPP_
#define VEHICLE_CLASS_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <array>

// All pose/linear quantities use ONE control world frame. Rates use physical
// body FRD axes. A snapshot is published and consumed under one mutex.
struct vehicle_state_snapshot {
    using Clock = std::chrono::steady_clock;
    uint64_t pixhawktime = 0;
    uint64_t sample_time = 0;
    Clock::time_point received_at{};
    bool valid = false;
    bool reference_ready = false;
    bool reference_fault = false;
    double x = 0, y = 0, z = 0;
    double q0 = 1, q1 = 0, q2 = 0, q3 = 0;
    double vx = 0, vy = 0, vz = 0;
    double rollspeed = 0, pitchspeed = 0, yawspeed = 0;
    double roll = 0, pitch = 0, yaw = 0;
    // Frozen capture metadata (incoming world frame), for diagnostics.
    std::array<double, 3> initial_position_world{};
    double initial_yaw_world = 0;
    uint64_t reference_timestamp = 0;
    uint8_t pose_frame = 0;
    uint8_t reset_counter = 0;

    bool usable(Clock::time_point now, double timeout_s) const {
        const double age = std::chrono::duration<double>(now - received_at).count();
        return valid && reference_ready && !reference_fault &&
               age >= 0.0 && age <= timeout_s;
    }
};

class vehicle_states {
public:
    vehicle_states(uint64_t initial_pix_time = 0, double initial_control_time = 0,
                   double initial_x = 0, double initial_y = 0, double initial_z = 0,
                   double initial_q0 = 1, double initial_q1 = 0, double initial_q2 = 0, double initial_q3 = 0,
                   double initial_vx = 0, double initial_vy = 0, double initial_vz = 0,
                   double initial_rollspeed = 0, double initial_pitchspeed = 0, double initial_yawspeed = 0,
                   double initial_roll = 0, double initial_pitch = 0, double initial_yaw = 0);

    vehicle_state_snapshot snapshot() const;
    void publish_snapshot(const vehicle_state_snapshot& value);

    uint64_t get_pixhawktime() const;
    void set_pixhawktime(uint64_t value);
    double get_controltime() const;
    void set_controltime(double value);

    // Compatibility accessors for diagnostics. Per-field writes invalidate
    // readiness; control must use publish_snapshot()/snapshot(), never these.
    double get_x() const;
    void set_x(double value);
    double get_y() const;
    void set_y(double value);
    double get_z() const;
    void set_z(double value);
    double get_q0() const;
    void set_q0(double value);
    double get_q1() const;
    void set_q1(double value);
    double get_q2() const;
    void set_q2(double value);
    double get_q3() const;
    void set_q3(double value);
    double get_vx() const;
    void set_vx(double value);
    double get_vy() const;
    void set_vy(double value);
    double get_vz() const;
    void set_vz(double value);
    double get_rollspeed() const;
    void set_rollspeed(double value);
    double get_pitchspeed() const;
    void set_pitchspeed(double value);
    double get_yawspeed() const;
    void set_yawspeed(double value);
    double get_roll() const;
    void set_roll(double value);
    double get_pitch() const;
    void set_pitch(double value);
    double get_yaw() const;
    void set_yaw(double value);
private:
    mutable std::mutex state_mutex_;
    vehicle_state_snapshot state_;
    std::atomic<double> control_time_;
};
#endif
