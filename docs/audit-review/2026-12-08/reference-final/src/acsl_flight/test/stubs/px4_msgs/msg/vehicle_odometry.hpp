// SPDX-License-Identifier: BSD-3-Clause
// TEST ONLY: subset of checked-in PX4 message fields.
#pragma once
#include <array>
#include <memory>
#include <cstdint>
namespace px4_msgs { namespace msg {

struct VehicleOdometry {
 using UniquePtr=std::unique_ptr<VehicleOdometry>;
 uint64_t timestamp=0,timestamp_sample=0;
 uint8_t pose_frame=0,velocity_frame=0,reset_counter=0;
 std::array<float,3> position{},velocity{},angular_velocity{};
 std::array<float,4> q{1,0,0,0};
};
}}
