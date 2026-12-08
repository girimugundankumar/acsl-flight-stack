// SPDX-License-Identifier: BSD-3-Clause
// TEST ONLY: subset of checked-in PX4 message fields.
#pragma once
#include <array>
#include <memory>
#include <cstdint>
namespace px4_msgs { namespace msg {

struct ActuatorMotors {
 uint64_t timestamp=0; uint16_t reversible_flags=0;
 std::array<float,12> control{};
};
}}
