// SPDX-License-Identifier: BSD-3-Clause
// TEST ONLY: subset of checked-in PX4 message fields.
#pragma once
#include <array>
#include <memory>
#include <cstdint>
namespace px4_msgs { namespace msg {

struct OffboardControlMode {
 uint64_t timestamp=0;
 bool position=false,velocity=false,acceleration=false,attitude=false,body_rate=false;
 bool thrust_and_torque=false,direct_actuator=false;
};
}}
