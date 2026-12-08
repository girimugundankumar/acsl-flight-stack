// SPDX-License-Identifier: BSD-3-Clause
// TEST ONLY: record controller inputs. This is not a flight controller.
#pragma once
#include <array>
#include <functional>
#include <string>
#include "flight_params.hpp"
#ifndef TEST_MOTOR_COUNT
#define TEST_MOTOR_COUNT 4
#endif
inline constexpr int motors_in_use=TEST_MOTOR_COUNT;
namespace test_controller {
inline unsigned updates=0, runs=0;
inline std::array<double,17> last{};
inline std::function<void()> run_hook;
struct Controller {
    Controller(flight_params*,const std::string&) {}
    template<class... T> void update(T... args) { last={static_cast<double>(args)...}; ++updates; }
    void run(double) { ++runs; if(run_hook) run_hook(); }
    float get_t1() const { return .1F; } float get_t2() const { return .1F; }
    float get_t3() const { return .1F; } float get_t4() const { return .1F; }
    float get_t5() const { return .1F; } float get_t6() const { return .1F; }
    float get_t7() const { return .1F; } float get_t8() const { return .1F; }
};
}
using _picked_controller_ = test_controller::Controller;
