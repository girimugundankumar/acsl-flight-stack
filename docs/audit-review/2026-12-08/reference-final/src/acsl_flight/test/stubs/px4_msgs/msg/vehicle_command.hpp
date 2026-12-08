// SPDX-License-Identifier: BSD-3-Clause
// TEST ONLY: subset of checked-in PX4 message fields.
#pragma once
#include <array>
#include <memory>
#include <cstdint>
namespace px4_msgs { namespace msg {

struct VehicleCommand {
 static constexpr uint16_t VEHICLE_CMD_COMPONENT_ARM_DISARM=400, VEHICLE_CMD_DO_SET_MODE=176;
 uint64_t timestamp=0;
 uint16_t command=0,source_component=0;
 uint8_t target_system=0,target_component=0,source_system=0;
 float param1=0,param2=0; bool from_external=false;
};
}}
